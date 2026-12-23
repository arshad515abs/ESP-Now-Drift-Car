#include <ESP8266WiFi.h>
#include <espnow.h>
#include <Servo.h>
#include <Wire.h>
// ============== PIN DEFINITIONS ==============
// Motor Driver Pins
#define COMMON_PWM_PIN 2 // GPIO2 (D4) - Motor speed control
#define EXTRA_PWM_PIN 14 // GPIO14 (D5) - Extra PWM controlled by D4 button
// Servo Pin
#define SERVO_PIN 0 // GPIO0 (D3) - Steering servo
// MRSC Inputs
#define GAIN_POT A0
#define INVERSE_MPU_DIRECTION 12 // GPIO12 (D6) - MPU direction inversion switch
// MPU-6050: SDA on D2 (GPIO4), SCL on D1 (GPIO5)
// ============== SERVO CONFIGURATION ==============
#define SERVO_MIN_ANGLE 0
#define SERVO_MAX_ANGLE 180
#define SERVO_CENTER_ANGLE 105
#define SERVO_SMOOTHING 0.15 // Interpolation factor (0-1, higher = faster)
// ============== CONTROL CONSTANTS ==============
#define MAX_JOYSTICK_VALUE 500
#define MAX_PWM_OUTPUT 255
#define JOYSTICK_DEADZONE 50
#define JOYSTICK_CHANGE_THRESHOLD 20
#define TIMEOUT_MS 200
#define UPDATE_INTERVAL_MS 20 // 50Hz update rate
// ============== MRSC CONSTANTS ==============
const float codeVersion = 0.3;
const float headingMultiplier = 2.0;
const int STEER_UNITS_MAX = 50; // +/-50 units for steering
// ============== YAW ANGLE FILTERING ==============
float filtered_yaw_angle = 0.0f;
float filtered_yaw_rate   = 0.0f;  // Optional: filter rate too
const float YAW_FILTER_ALPHA     = 0.94f;      // Increased smoothing for better hold
const float YAW_RATE_FILTER_ALPHA = 0.85f;     // Filter yaw rate to reduce noise in integration
const float MAX_TILT_DEG_FOR_YAW  = 25.0f;     // If |pitch| or |roll| > this → don't integrate yaw
const float YAW_RESET_THRESHOLD   = 8.0f;      // Reset yaw when joystick near center & low rate
float acc_roll  = 0.0f;   // Computed from accel (deg)
float acc_pitch = 0.0f;
// ============== DATA STRUCTURE ==============
typedef struct {
  int joy1_x;
  int joy1_y;
  int joy2_x;
  int joy2_y;
  uint8_t buttons; // Bit 0: D1, Bit 1: D3, Bit 2: D4, Bit 3: D6, Bit 4: D8, Bit 5: RX, Bit 6: TX
  uint32_t timestamp;
  uint8_t battery_level;
  bool connection_ok;
  uint8_t receiver_id;
} JoystickData;
JoystickData receivedData;
// ============== SERVO & MRSC OBJECTS ==============
Servo steeringServo;
float currentServoAngle = SERVO_CENTER_ANGLE;
float targetServoAngle = SERVO_CENTER_ANGLE;
float minSteeringAngle = SERVO_CENTER_ANGLE;
float maxSteeringAngle = SERVO_CENTER_ANGLE;
float yaw_rate = 0;
float yaw_angle = 0;
byte mrscGain = 80;
bool mpuInversed = false;
// ============== BUTTON STATE TRACKING ==============
bool buttonStates[7]; // [0:D1, 1:D3, 2:D4, 3:D6, 4:D8, 5:RX, 6:TX]
bool prevButtonStates[7];
const char* buttonNames[7] = {"D1", "D3", "D4", "D6", "D8", "RX", "TX"};
// Button indices
const int TX_BTN_D4_INDEX = 2; // D4 for extra PWM control
// ============== JOYSTICK STATE TRACKING ==============
int prevJoy1_x = 0, prevJoy1_y = 0, prevJoy2_x = 0, prevJoy2_y = 0;
// ============== TIMING VARIABLES ==============
unsigned long lastPacketTime = 0;
unsigned long lastUpdateTime = 0;
// ============== PRINT JOYSTICK VALUES ==============
void printJoystickValues() {
  // Check for significant Joy1 movement (Motor control)
  if (abs(receivedData.joy1_x - prevJoy1_x) > JOYSTICK_CHANGE_THRESHOLD ||
      abs(receivedData.joy1_y - prevJoy1_y) > JOYSTICK_CHANGE_THRESHOLD) {
    Serial.print("🕹️ Joy1 (Motor): X=");
    Serial.print(receivedData.joy1_x);
    Serial.print(", Y=");
    Serial.print(receivedData.joy1_y);
  
    // Add direction description
    if (abs(receivedData.joy1_y) > abs(receivedData.joy1_x)) {
      if (receivedData.joy1_y > 50) Serial.print(" [Forward]");
      else if (receivedData.joy1_y < -50) Serial.print(" [Backward]");
    } else if (abs(receivedData.joy1_x) > 50) {
      if (receivedData.joy1_x > 50) Serial.print(" [Right Turn]");
      else if (receivedData.joy1_x < -50) Serial.print(" [Left Turn]");
    }
    Serial.println();
  
    prevJoy1_x = receivedData.joy1_x;
    prevJoy1_y = receivedData.joy1_y;
  }
  // Check Joy2 movement (Steering control)
  if (abs(receivedData.joy2_x - prevJoy2_x) > JOYSTICK_CHANGE_THRESHOLD ||
      abs(receivedData.joy2_y - prevJoy2_y) > JOYSTICK_CHANGE_THRESHOLD) {
    Serial.print("🕹️ Joy2 (Steering): X=");
    Serial.print(receivedData.joy2_x);
    Serial.print(", Y=");
    Serial.println(receivedData.joy2_y);
  
    prevJoy2_x = receivedData.joy2_x;
    prevJoy2_y = receivedData.joy2_y;
  }
}
// ============== PRINT BUTTON CHANGES ==============
void printButtonChanges() {
  bool anyButtonChanged = false;
  String pressedButtons = "";
  String releasedButtons = "";
  for (int i = 0; i < 7; i++) {
    if (buttonStates[i] != prevButtonStates[i]) {
      anyButtonChanged = true;
      if (buttonStates[i]) {
        if (pressedButtons != "") pressedButtons += ", ";
        pressedButtons += buttonNames[i];
      } else {
        if (releasedButtons != "") releasedButtons += ", ";
        releasedButtons += buttonNames[i];
      }
      prevButtonStates[i] = buttonStates[i];
    }
  }
  if (anyButtonChanged) {
    if (pressedButtons != "") {
      Serial.print("🔘 Button PRESSED: ");
      Serial.println(pressedButtons);
    }
    if (releasedButtons != "") {
      Serial.print("⚪ Button RELEASED: ");
      Serial.println(releasedButtons);
    }
  }
}
// ============== ESP-NOW CALLBACK ==============
void OnDataRecv(uint8_t *mac, uint8_t *incomingData, uint8_t len) {
  memcpy(&receivedData, incomingData, sizeof(receivedData));
  lastPacketTime = millis();
 
  // Unpack button states
  for (int i = 0; i < 7; i++) {
    buttonStates[i] = (receivedData.buttons & (1 << i)) != 0;
  }
 
  // Print joystick and button changes
  printJoystickValues();
  printButtonChanges();
}
// ============== MPU-6050 SETUP ==============
void setupMpu6050() {
  Wire.begin(4, 5); // SDA=GPIO4 (D2), SCL=GPIO5 (D1)
  Wire.beginTransmission(0x68);
  Wire.write(0x6B);  // PWR_MGMT_1 register
  Wire.write(0);     // Wake up MPU-6050
  Wire.endTransmission(true);
  Wire.beginTransmission(0x68);
  Wire.write(0x1B);  // GYRO_CONFIG register
  Wire.write(0x00);  // +/- 250 deg/s
  Wire.endTransmission(true);
  Serial.println("✓ MPU-6050 initialized (SDA=D2, SCL=D1)");
}
// ============== READ MPU-6050 DATA ==============
void readMpu6050Data() {
  Wire.beginTransmission(0x68);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(0x68, (uint8_t)14, true);
  
  int16_t AcX = (Wire.read() << 8) | Wire.read();
  int16_t AcY = (Wire.read() << 8) | Wire.read();
  int16_t AcZ = (Wire.read() << 8) | Wire.read();
  int16_t Tmp = (Wire.read() << 8) | Wire.read();
  int16_t GyX = (Wire.read() << 8) | Wire.read();
  int16_t GyY = (Wire.read() << 8) | Wire.read();
  int16_t GyZ = (Wire.read() << 8) | Wire.read();

  // Raw gyro → deg/s (±250 dps scale = /131)
  float raw_yaw_rate = GyZ / 131.0f;

  // Filter yaw rate first (reduces noisy integration)
  filtered_yaw_rate = filtered_yaw_rate * YAW_RATE_FILTER_ALPHA + raw_yaw_rate * (1.0f - YAW_RATE_FILTER_ALPHA);

  float delta_angle = filtered_yaw_rate * (UPDATE_INTERVAL_MS / 1000.0f);
  yaw_angle += delta_angle;

  // Compute approximate pitch & roll from accelerometer (for tilt check)
  // Normalize accel (assume ~16384 LSB/g for ±2g default range)
  float ax = AcX / 16384.0f;
  float ay = AcY / 16384.0f;
  float az = AcZ / 16384.0f;

  acc_roll  = atan2(ay, sqrt(ax*ax + az*az)) * 57.2958f;   // deg
  acc_pitch = atan2(-ax, sqrt(ay*ay + az*az)) * 57.2958f;  // deg (sign depending on mounting)

  // Drift protection & tilt-based pause
  bool is_level = (abs(acc_pitch) < MAX_TILT_DEG_FOR_YAW) && (abs(acc_roll) < MAX_TILT_DEG_FOR_YAW);

  if (!is_level) {
    // Vehicle tilted → don't trust gyro integration for heading (bumps/vibrations)
    yaw_angle -= delta_angle;  // undo this step
    // Optionally: Serial.println("Tilt detected → yaw integration paused");
  }

  // EMA filter on final yaw angle
  filtered_yaw_angle = filtered_yaw_angle * YAW_FILTER_ALPHA + yaw_angle * (1.0f - YAW_FILTER_ALPHA);

  // Aggressive reset when joystick centered + low yaw rate + level
  float joy2_x_abs = abs(receivedData.joy2_x);
  if (joy2_x_abs < JOYSTICK_DEADZONE * 1.5 && abs(filtered_yaw_rate) < 2.0f && is_level) {
    if (abs(filtered_yaw_angle) > YAW_RESET_THRESHOLD) {
      filtered_yaw_angle *= 0.85f;  // slowly pull back toward 0 (or set =0 for instant)
      yaw_angle = filtered_yaw_angle;
      // Serial.println("Yaw auto-reset (centered & stable)");
    }
  }

  // Ultimate wind-up protection
  if (abs(yaw_angle) > 180.0f) {
    yaw_angle = (yaw_angle > 0) ? 180.0f : -180.0f;
    filtered_yaw_angle = yaw_angle;
  }
}
// ============== READ MRSC INPUTS ==============
void readInputs() {
  mrscGain = map(analogRead(GAIN_POT), 0, 1023, 0, 100);
  mpuInversed = !digitalRead(INVERSE_MPU_DIRECTION);
}
// ============== DETECT STEERING RANGE ==============
void detectSteeringRange() {
  int joy2_x = receivedData.joy2_x;
  if (abs(joy2_x) < JOYSTICK_DEADZONE) return;
  float servoAngle = map((float)joy2_x, -(float)MAX_JOYSTICK_VALUE, (float)MAX_JOYSTICK_VALUE,
                         (float)SERVO_MAX_ANGLE, (float)SERVO_MIN_ANGLE);
  servoAngle = constrain(servoAngle, (float)SERVO_MIN_ANGLE, (float)SERVO_MAX_ANGLE);
  if (servoAngle < minSteeringAngle) {
    minSteeringAngle = servoAngle;
    Serial.print("🔧 Calibrating: New min angle: ");
    Serial.println(minSteeringAngle);
  }
  if (servoAngle > maxSteeringAngle) {
    maxSteeringAngle = servoAngle;
    Serial.print("🔧 Calibrating: New max angle: ");
    Serial.println(maxSteeringAngle);
  }
}
// ============== MRSC CALCULATIONS ==============
void mrsc() {
  readMpu6050Data();
  float turnRateSetPoint = map((float)receivedData.joy2_x, -(float)MAX_JOYSTICK_VALUE, (float)MAX_JOYSTICK_VALUE, -STEER_UNITS_MAX, STEER_UNITS_MAX);
  float steering = fabs(turnRateSetPoint);
  int gain = map((int)steering, 0, STEER_UNITS_MAX, mrscGain, mrscGain / 5);
  float gyroFeedback;
  if (steering < 5 && mrscGain > 85) {
    // Heading hold – use filtered & tilt-protected yaw
    gyroFeedback = filtered_yaw_angle * headingMultiplier;
  } else {
    gyroFeedback = filtered_yaw_rate * 50.0f;
    yaw_angle = 0.0f;
    filtered_yaw_angle = 0.0f;
    filtered_yaw_rate = 0.0f;
  }
  float correction = gyroFeedback * gain / 100.0f;
  float steeringAngle;
  if (mpuInversed) {
    steeringAngle = turnRateSetPoint + correction;
  } else {
    steeringAngle = turnRateSetPoint - correction;
  }
  steeringAngle = constrain(steeringAngle, -STEER_UNITS_MAX, STEER_UNITS_MAX);
  targetServoAngle = map(steeringAngle, -STEER_UNITS_MAX, STEER_UNITS_MAX, maxSteeringAngle, minSteeringAngle);
}
// ============== PROCESS MOTOR CONTROL ==============
void processMotorControl() {
  int ySpeed = receivedData.joy1_y; // Joy1 Y for motor speed
 
  // Determine joystick state
  bool isJoystickCentered = (abs(ySpeed) < JOYSTICK_DEADZONE);
  int joystickPwmOutput = 0;
 
  if (!isJoystickCentered) {
    joystickPwmOutput = map(abs(ySpeed), 0, MAX_JOYSTICK_VALUE, 0, MAX_PWM_OUTPUT);
    joystickPwmOutput = constrain(joystickPwmOutput, 0, MAX_PWM_OUTPUT);
   
    if (ySpeed > 0) {
      Serial.print("⬆️ Moving Forward - PWM: ");
      Serial.println(joystickPwmOutput);
    } else if (ySpeed < 0) {
      Serial.print("⬇️ Moving Backward - PWM: ");
      Serial.println(joystickPwmOutput);
    }
  } else {
    Serial.println("⏸️ Joystick Centered - Motors Stopped");
  }
 
  // Apply PWM to motor
  analogWrite(COMMON_PWM_PIN, joystickPwmOutput);
}
// ============== PROCESS EXTRA PWM (D4 BUTTON) ==============
void processExtraPWM() {
  int extraPwm = 0;
  if (buttonStates[TX_BTN_D4_INDEX]) {
    extraPwm = 128; // 50% duty cycle
    Serial.println("🔧 D5 PWM set to 128 (50% brightness) - D4 pressed");
  }
  analogWrite(EXTRA_PWM_PIN, extraPwm);
}
// ============== SMOOTH SERVO MOVEMENT ==============
void smoothServo() {
  // Linear interpolation for smooth movement
  currentServoAngle += (targetServoAngle - currentServoAngle) * SERVO_SMOOTHING;
 
  // Write to servo
  steeringServo.write(constrain(currentServoAngle, SERVO_MIN_ANGLE, SERVO_MAX_ANGLE));
}
// ============== HANDLE TIMEOUT ==============
void handleTimeout() {
  static bool timeoutActive = false;
 
  if (millis() - lastPacketTime > TIMEOUT_MS && lastPacketTime > 0) {
    if (!timeoutActive) {
      Serial.println("⚠️ Communication timeout - stopping all motors & centering steering");
      timeoutActive = true;
    }
   
    // Safety: stop motors and center steering
    analogWrite(COMMON_PWM_PIN, 0);
    analogWrite(EXTRA_PWM_PIN, 0);
    targetServoAngle = SERVO_CENTER_ANGLE;
    yaw_angle = 0;
  } else {
    if (timeoutActive) {
      Serial.println("✓ Communication restored");
      timeoutActive = false;
    }
  }
}
// ============== SETUP ==============
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=== ESP8266 MRSC Robot Controller v0.3 ===");
 
  // Initialize button states
  for (int i = 0; i < 7; i++) {
    prevButtonStates[i] = false;
  }
 
  // Initialize Motor Driver pins
  pinMode(COMMON_PWM_PIN, OUTPUT);
  pinMode(EXTRA_PWM_PIN, OUTPUT);
  analogWrite(COMMON_PWM_PIN, 0);
  analogWrite(EXTRA_PWM_PIN, 0);
  Serial.println("✓ Motor driver pins initialized");
 
  // Initialize MRSC pins
  pinMode(INVERSE_MPU_DIRECTION, INPUT_PULLUP);
  Serial.println("✓ MRSC input pins initialized");
 
  // Initialize servo
  steeringServo.attach(SERVO_PIN);
  steeringServo.write(SERVO_CENTER_ANGLE);
  Serial.println("✓ Steering servo initialized");
 
  // Initialize MPU-6050
  setupMpu6050();
 
  Serial.println("\nPin Configuration:");
  Serial.println(" • D4 (GPIO2): Motor speed PWM");
  Serial.println(" • D5 (GPIO14): Extra PWM (D4 button controlled)");
  Serial.println(" • D3 (GPIO0): Steering servo");
  Serial.println(" • A0: MRSC Gain Pot");
  Serial.println(" • D6 (GPIO12): MPU Direction Inverse Switch");
  Serial.println(" • D2 (GPIO4): MPU-6050 SDA");
  Serial.println(" • D1 (GPIO5): MPU-6050 SCL");
 
  // Initialize ESP-NOW
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  Serial.print("MAC Address: ");
  Serial.println(WiFi.macAddress());
 
  if (esp_now_init() != 0) {
    Serial.println("✗ ESP-NOW Init Failed!");
    delay(1000);
    ESP.restart();
  }
 
  esp_now_set_self_role(ESP_NOW_ROLE_SLAVE);
  esp_now_register_recv_cb(OnDataRecv);
  Serial.println("✓ ESP-NOW initialized");
 
  Serial.println("\n=== Setup Complete ===");
  Serial.println("Control Mapping:");
  Serial.println("• Joy1 Y: Motor speed (forward/backward)");
  Serial.println("• Joy2 X: Base steering (reversed, with MRSC overlay)");
  Serial.println("• D4 button: Extra PWM on D5 (50% duty cycle)");
  Serial.println("• A0 Pot: MRSC Gain (0-100%, note: ESP ADC 0-1V range)");
  Serial.println("• D6 Switch: MPU Inverse (open=normal, GND=invert)");
  Serial.println("• Move Joy2 full left/right to calibrate steering range");
  Serial.println("\n📡 Waiting for controller input...\n");
 
  lastUpdateTime = millis();
}
// ============== MAIN LOOP ==============
void loop() {
  unsigned long currentTime = millis();
 
  // Handle timeout first
  handleTimeout();
 
  // Update at fixed interval (50Hz)
  if (currentTime - lastUpdateTime >= UPDATE_INTERVAL_MS) {
    lastUpdateTime = currentTime;
   
    // Only process controls if not in timeout
    if (millis() - lastPacketTime <= TIMEOUT_MS || lastPacketTime == 0) {
      readInputs();
      detectSteeringRange();
      mrsc();
      processMotorControl();
      processExtraPWM();
      smoothServo();
    }
   
    // Debug output every 500ms
    static unsigned long lastDebug = 0;
    if (currentTime - lastDebug > 500) {
      Serial.print("📊 Servo: ");
      Serial.print(currentServoAngle, 1);
      Serial.print("° | Motor PWM: ");
      Serial.print(analogRead(COMMON_PWM_PIN));  // Note: analogRead on PWM pin may not reflect output accurately
      Serial.print(" | MRSC Gain: ");
      Serial.print(mrscGain);
      Serial.print(" | Yaw Rate: ");
      Serial.println(yaw_rate, 1);
      lastDebug = currentTime;
    }
  }
 
  // Status update every 30 seconds
  static unsigned long lastStatus = 0;
  if (currentTime - lastStatus > 30000) {
    Serial.print("📊 Status - Uptime: ");
    Serial.print(currentTime / 1000);
    Serial.print("s | ESP-NOW: ");
    Serial.print((currentTime - lastPacketTime < 1000) ? "✓ Active" : "✗ No signal");
    Serial.print(" | Steering Range: ");
    Serial.print(minSteeringAngle);
    Serial.print("-");
    Serial.println(maxSteeringAngle);
    lastStatus = currentTime;
  }
 
  yield(); // Allow ESP8266 to handle WiFi tasks
}
