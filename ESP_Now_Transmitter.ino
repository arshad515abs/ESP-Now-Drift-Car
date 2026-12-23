#include <ESP8266WiFi.h>
#include <espnow.h>
//#define DEBUG // Comment out to disable debug output for cleaner production output
// ============== ESP-NOW CONFIGURATION ==============
// Receiver MAC Addresses
uint8_t receiver1MAC[] = {0xBC, 0xDD, 0xC2, 0x47, 0xBC, 0x77}; // Original receiver
uint8_t receiver2MAC[] = {0x1C, 0xC3, 0xAB, 0xB4, 0xA0, 0x5C}; // New ESP32 receiver esp 32 one
// Data structure for transmission (must match receiver)
typedef struct {
  // Joystick data
  int joy1_x;
  int joy1_y;
  int joy2_x;
  int joy2_y;
  // Button data (packed into single byte for efficiency)
  uint8_t buttons; // Bit 0-3: D1,D3,D4,D6 | Bit 4: D8 | Bit 5: RX | Bit 6: TX | Bit 7: Reserved
  // Status data
  uint32_t timestamp;
  uint8_t battery_level; // Reserved for future battery monitoring
  bool connection_ok;
  uint8_t receiver_id; // New field to identify which receiver this data is for
} JoystickData;
JoystickData txDataReceiver1;
JoystickData txDataReceiver2;
// Transmission statistics for both receivers
struct TransmissionStats {
  unsigned long totalSent;
  unsigned long totalFailed;
  unsigned long lastSuccessTime;
  bool isConnected;
};
TransmissionStats txStats1 = {0, 0, 0, false}; // Stats for receiver 1
TransmissionStats txStats2 = {0, 0, 0, false}; // Stats for receiver 2
// ============== JOYSTICK CONFIGURATION ==============
// Calibration data structure
struct JoystickCalibration {
  int xCenter;
  int yCenter;
  bool isCalibrated;
};
// Global calibration data
JoystickCalibration joystick1 = {0, 0, false};
JoystickCalibration joystick2 = {0, 0, false};
// Hardware pin definitions
const int JOY1_X_SELECT = D2; // Joystick 1 X-axis select
const int JOY1_Y_SELECT = D5; // Joystick 1 Y-axis select
const int JOY2_X_SELECT = D0; // Joystick 2 X-axis select
const int JOY2_Y_SELECT = D7; // Joystick 2 Y-axis select
const int ANALOG_INPUT = A0; // Shared analog input
// Button pin definitions
const int REGULAR_BUTTON_PINS[] = {D1, D3, D4, D6}; // Regular buttons (pull-up)
const int NUM_REGULAR_BUTTONS = 4;
const int D8_BUTTON_PIN = D8; // Special button (hardware pull-down)
const int RX_BUTTON_PIN = 3; // RX pin as button (GPIO3)
const int TX_BUTTON_PIN = 1; // TX pin as button (GPIO1)
// Configuration constants
const int DEAD_ZONE = 15; // Dead zone for center stability
const int MAX_ADJUSTED_VALUE = 500; // Output range ±500
const int CALIBRATION_SAMPLES = 150; // Samples for calibration
const int READING_SAMPLES = 15; // Samples for each reading
const int ADC_SETTLE_TIME = 5; // ADC settling time in ms
const int TRANSMISSION_INTERVAL = 5; // ESP-NOW transmission interval (200Hz when active)
// State tracking variables
struct JoystickState {
  int xAdjusted;
  int yAdjusted;
  bool hasChanged;
};
// Global state variables
JoystickState joy1State = {0, 0, false};
JoystickState joy2State = {0, 0, false};
bool regularButtonStates[NUM_REGULAR_BUTTONS] = {false, false, false, false};
bool lastRegularButtonStates[NUM_REGULAR_BUTTONS] = {false, false, false, false};
bool d8ButtonState = false;
bool lastD8ButtonState = false;
bool rxButtonState = false;
bool lastRxButtonState = false;
bool txButtonState = false;
bool lastTxButtonState = false;
unsigned long lastTransmissionTime = 0;
bool wasActive = false;
// Control mode: 0 = both receivers get same data, 1 = Joy1+buttons->Rec1, Joy2->Rec2, 2 = alternate control
uint8_t controlMode = 0; // Default to mirror mode
// ============== ESP-NOW FUNCTIONS ==============
void initESPNow() {
  // Set WiFi mode to Station
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  // Print MAC address for reference
  Serial.println("=== ESP-NOW DUAL TRANSMITTER SETUP ===");
  Serial.print("Transmitter MAC Address: ");
  Serial.println(WiFi.macAddress());
  // Initialize ESP-NOW
  if (esp_now_init() != 0) {
    Serial.println("ERROR: ESP-NOW initialization failed!");
    ESP.restart();
  }
  Serial.println("ESP-NOW initialized successfully");
  // Set ESP-NOW role
  esp_now_set_self_role(ESP_NOW_ROLE_CONTROLLER);
  // Register send callback
  esp_now_register_send_cb(onDataSent);
  // Add receiver peers
  esp_now_add_peer(receiver1MAC, ESP_NOW_ROLE_SLAVE, 1, NULL, 0);
  esp_now_add_peer(receiver2MAC, ESP_NOW_ROLE_SLAVE, 1, NULL, 0);
  Serial.print("Added receiver 1 peer: ");
  for (int i = 0; i < 6; i++) {
    Serial.printf("%02X", receiver1MAC[i]);
    if (i < 5) Serial.print(":");
  }
  Serial.println();
 
  Serial.print("Added receiver 2 peer: ");
  for (int i = 0; i < 6; i++) {
    Serial.printf("%02X", receiver2MAC[i]);
    if (i < 5) Serial.print(":");
  }
  Serial.println();
 
  Serial.println("Control Mode: 0 (Mirror Mode - Same data to both receivers)");
  Serial.println("=======================================");
}
void onDataSent(uint8_t *mac_addr, uint8_t sendStatus) {
  // Determine which receiver this callback is for
  bool isReceiver1 = true;
  for (int i = 0; i < 6; i++) {
    if (mac_addr[i] != receiver1MAC[i]) {
      isReceiver1 = false;
      break;
    }
  }
 
  TransmissionStats* stats = isReceiver1 ? &txStats1 : &txStats2;
  stats->totalSent++;
  if (sendStatus == 0) {
    stats->lastSuccessTime = millis();
    stats->isConnected = true;
  
#ifdef DEBUG
    Serial.printf("✓ Data sent successfully to receiver %d\n", isReceiver1 ? 1 : 2);
#endif
  } else {
    stats->totalFailed++;
  
    // Consider connection lost if multiple failures
    if (millis() - stats->lastSuccessTime > 5000) {
      stats->isConnected = false;
    }
  
#ifdef DEBUG
    Serial.printf("✗ Data send failed to receiver %d\n", isReceiver1 ? 1 : 2);
#endif
  }
}
void packButtonData(JoystickData* data, bool includeAllButtons) {
  // Pack all button states into a single byte for efficient transmission
  data->buttons = 0;
  if (includeAllButtons || controlMode == 0) {
    // Pack regular buttons (D1, D3, D4, D6) into bits 0-3
    for (int i = 0; i < NUM_REGULAR_BUTTONS; i++) {
      if (regularButtonStates[i]) {
        data->buttons |= (1 << i);
      }
    }
  
    // Pack D8 button into bit 4
    if (d8ButtonState) {
      data->buttons |= (1 << 4);
    }
  
    // Pack RX button into bit 5
    if (rxButtonState) {
      data->buttons |= (1 << 5);
    }
  
    // Pack TX button into bit 6
    if (txButtonState) {
      data->buttons |= (1 << 6);
    }
  }
  // If includeAllButtons is false and controlMode != 0, buttons remain 0
}
void prepareDataForReceivers() {
  uint32_t currentTime = millis();
 
  switch (controlMode) {
    case 0: // Both receivers get same data
      // Receiver 1 data
      txDataReceiver1.joy1_x = joy1State.xAdjusted;
      txDataReceiver1.joy1_y = joy1State.yAdjusted;
      txDataReceiver1.joy2_x = joy2State.xAdjusted;
      txDataReceiver1.joy2_y = joy2State.yAdjusted;
      packButtonData(&txDataReceiver1, true);
      txDataReceiver1.timestamp = currentTime;
      txDataReceiver1.battery_level = 100;
      txDataReceiver1.connection_ok = txStats1.isConnected;
      txDataReceiver1.receiver_id = 1;
     
      // Receiver 2 data (same as receiver 1)
      txDataReceiver2 = txDataReceiver1;
      txDataReceiver2.connection_ok = txStats2.isConnected;
      txDataReceiver2.receiver_id = 2;
      break;
     
    case 1: // Joy1+Buttons -> Receiver1, Joy2 -> Receiver2
    default:
      // Receiver 1 gets Joy1 + all buttons
      txDataReceiver1.joy1_x = joy1State.xAdjusted;
      txDataReceiver1.joy1_y = joy1State.yAdjusted;
      txDataReceiver1.joy2_x = 0; // Clear Joy2 for receiver 1
      txDataReceiver1.joy2_y = 0;
      packButtonData(&txDataReceiver1, true);
      txDataReceiver1.timestamp = currentTime;
      txDataReceiver1.battery_level = 100;
      txDataReceiver1.connection_ok = txStats1.isConnected;
      txDataReceiver1.receiver_id = 1;
     
      // Receiver 2 gets Joy2 only
      txDataReceiver2.joy1_x = 0; // Clear Joy1 for receiver 2
      txDataReceiver2.joy1_y = 0;
      txDataReceiver2.joy2_x = joy2State.xAdjusted;
      txDataReceiver2.joy2_y = joy2State.yAdjusted;
      packButtonData(&txDataReceiver2, false); // No buttons for receiver 2
      txDataReceiver2.timestamp = currentTime;
      txDataReceiver2.battery_level = 100;
      txDataReceiver2.connection_ok = txStats2.isConnected;
      txDataReceiver2.receiver_id = 2;
      break;
  }
}
void transmitData() {
  // Prepare data for both receivers
  prepareDataForReceivers();
 
  // Send to receiver 1
  esp_now_send(receiver1MAC, (uint8_t*)&txDataReceiver1, sizeof(txDataReceiver1));
 
  // Small delay between transmissions to avoid interference
  delayMicroseconds(500);
 
  // Send to receiver 2
  esp_now_send(receiver2MAC, (uint8_t*)&txDataReceiver2, sizeof(txDataReceiver2));
#ifdef DEBUG
  // Print transmission data occasionally
  static unsigned long lastPrintTime = 0;
  if (millis() - lastPrintTime > 2000) {
    Serial.println("--- Transmission Data ---");
    Serial.printf("Mode: %d | Joy1: X=%d, Y=%d | Joy2: X=%d, Y=%d\n",
                  controlMode, joy1State.xAdjusted, joy1State.yAdjusted,
                  joy2State.xAdjusted, joy2State.yAdjusted);
    Serial.printf("Buttons: 0x%02X (D1:%d D3:%d D4:%d D6:%d D8:%d RX:%d TX:%d)\n",
                  txDataReceiver1.buttons,
                  regularButtonStates[0], regularButtonStates[1], regularButtonStates[2], regularButtonStates[3],
                  d8ButtonState, rxButtonState, txButtonState);
    Serial.printf("Rec1 Connected: %s | Stats: Sent=%lu, Failed=%lu\n",
                  txStats1.isConnected ? "Yes" : "No", txStats1.totalSent, txStats1.totalFailed);
    Serial.printf("Rec2 Connected: %s | Stats: Sent=%lu, Failed=%lu\n",
                  txStats2.isConnected ? "Yes" : "No", txStats2.totalSent, txStats2.totalFailed);
    Serial.println("------------------------");
    lastPrintTime = millis();
  }
#endif
}
// ============== JOYSTICK FUNCTIONS ==============
void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {
    // Wait for serial connection (with timeout)
  }
  Serial.println("=== ESP-NOW Dual Joystick Transmitter v2.0 ===");
  // Initialize hardware (non-RX/TX pins only)
  initializePins();
  Serial.println("Hardware initialized");
  // Initialize ESP-NOW
  initESPNow();
  // Calibrate joysticks
  calibrateJoysticks();
  Serial.println("System ready! Transmitting to dual receivers...");
  Serial.println("===============================================");
  // Now disable Serial and configure RX/TX as buttons (after all prints)
  Serial.end();
  delay(100);
  pinMode(RX_BUTTON_PIN, INPUT_PULLUP);
  pinMode(TX_BUTTON_PIN, INPUT_PULLUP);
}
void initializePins() {
  // Configure joystick selection pins
  pinMode(JOY1_X_SELECT, OUTPUT);
  pinMode(JOY1_Y_SELECT, OUTPUT);
  pinMode(JOY2_X_SELECT, OUTPUT);
  pinMode(JOY2_Y_SELECT, OUTPUT);
  // Configure analog input
  pinMode(ANALOG_INPUT, INPUT);
  // Configure regular button pins with pull-up resistors
  for (int i = 0; i < NUM_REGULAR_BUTTONS; i++) {
    pinMode(REGULAR_BUTTON_PINS[i], INPUT_PULLUP);
  }
  // Configure D8 with hardware pull-down
  pinMode(D8_BUTTON_PIN, INPUT);
  // Ensure all selection pins start LOW
  clearAllSelectionPins();
}
void clearAllSelectionPins() {
  digitalWrite(JOY1_X_SELECT, LOW);
  digitalWrite(JOY1_Y_SELECT, LOW);
  digitalWrite(JOY2_X_SELECT, LOW);
  digitalWrite(JOY2_Y_SELECT, LOW);
}
void calibrateJoysticks() {
  Serial.println("Starting calibration...");
  Serial.println("Please keep both joysticks centered and motionless.");
  Serial.println("Calibration will take approximately 3 seconds.");
  delay(1000);
  // Calibrate Joystick 1
  Serial.println("Calibrating Joystick 1...");
  joystick1.xCenter = calibrateAxis(JOY1_X_SELECT);
  joystick1.yCenter = calibrateAxis(JOY1_Y_SELECT);
  joystick1.isCalibrated = true;
  // Calibrate Joystick 2
  Serial.println("Calibrating Joystick 2...");
  joystick2.xCenter = calibrateAxis(JOY2_X_SELECT);
  joystick2.yCenter = calibrateAxis(JOY2_Y_SELECT);
  joystick2.isCalibrated = true;
  // Display results
  Serial.println("=== CALIBRATION COMPLETE ===");
  Serial.printf("Joystick 1 - X Center: %d | Y Center: %d\n", joystick1.xCenter, joystick1.yCenter);
  Serial.printf("Joystick 2 - X Center: %d | Y Center: %d\n", joystick2.xCenter, joystick2.yCenter);
  Serial.println("=============================");
}
int calibrateAxis(int selectPin) {
  long sum = 0;
  clearAllSelectionPins();
  digitalWrite(selectPin, HIGH);
  delay(ADC_SETTLE_TIME);
  for (int i = 0; i < CALIBRATION_SAMPLES; i++) {
    sum += analogRead(ANALOG_INPUT);
    delayMicroseconds(200);
  }
  digitalWrite(selectPin, LOW);
  delay(2);
  return sum / CALIBRATION_SAMPLES;
}
int readAxis(int selectPin) {
  int sum = 0;
  clearAllSelectionPins();
  digitalWrite(selectPin, HIGH);
  delay(ADC_SETTLE_TIME);
  for (int i = 0; i < READING_SAMPLES; i++) {
    sum += analogRead(ANALOG_INPUT);
    delayMicroseconds(150);
  }
  digitalWrite(selectPin, LOW);
  return sum / READING_SAMPLES;
}
int processAxisValue(int rawValue, int centerValue) {
  int adjusted = rawValue - centerValue;
  if (abs(adjusted) <= DEAD_ZONE) {
    adjusted = 0;
  } else {
    if (adjusted > 0) {
      adjusted -= DEAD_ZONE;
    } else {
      adjusted += DEAD_ZONE;
    }
  }
  adjusted = constrain(adjusted, -MAX_ADJUSTED_VALUE, MAX_ADJUSTED_VALUE);
  return adjusted;
}
void readJoystickStates() {
  // Read Joystick 1
  int joy1X = readAxis(JOY1_X_SELECT);
  int joy1Y = readAxis(JOY1_Y_SELECT);
  // Read Joystick 2
  int joy2X = readAxis(JOY2_X_SELECT);
  int joy2Y = readAxis(JOY2_Y_SELECT);
  // Process values
  int newJoy1X = processAxisValue(joy1X, joystick1.xCenter);
  int newJoy1Y = processAxisValue(joy1Y, joystick1.yCenter);
  int newJoy2X = processAxisValue(joy2X, joystick2.xCenter);
  int newJoy2Y = processAxisValue(joy2Y, joystick2.yCenter);
  // Check for changes
  joy1State.hasChanged = (newJoy1X != joy1State.xAdjusted || newJoy1Y != joy1State.yAdjusted);
  joy2State.hasChanged = (newJoy2X != joy2State.xAdjusted || newJoy2Y != joy2State.yAdjusted);
  // Update current state
  joy1State.xAdjusted = newJoy1X;
  joy1State.yAdjusted = newJoy1Y;
  joy2State.xAdjusted = newJoy2X;
  joy2State.yAdjusted = newJoy2Y;
}
void readButtonStates() {
  // Read regular buttons (D1, D3, D4, D6) - active LOW due to pull-up
  for (int i = 0; i < NUM_REGULAR_BUTTONS; i++) {
    regularButtonStates[i] = !digitalRead(REGULAR_BUTTON_PINS[i]);
  }
  // Read D8 button - active HIGH due to hardware pull-down
  d8ButtonState = digitalRead(D8_BUTTON_PIN);
  // Read RX button - active LOW due to pull-up
  rxButtonState = !digitalRead(RX_BUTTON_PIN);
  // Read TX button - active LOW due to pull-up
  txButtonState = !digitalRead(TX_BUTTON_PIN);
}
bool hasJoystickActivity() {
  return (joy1State.xAdjusted != 0 || joy1State.yAdjusted != 0 ||
          joy2State.xAdjusted != 0 || joy2State.yAdjusted != 0);
}
bool hasButtonActivity() {
  // Check regular buttons
  for (int i = 0; i < NUM_REGULAR_BUTTONS; i++) {
    if (regularButtonStates[i]) {
      return true;
    }
  }
  // Check special buttons
  return (d8ButtonState || rxButtonState || txButtonState);
}
bool hasDataChanged() {
  // Check for joystick changes
  if (joy1State.hasChanged || joy2State.hasChanged) {
    return true;
  }
  // Check for regular button changes
  for (int i = 0; i < NUM_REGULAR_BUTTONS; i++) {
    if (regularButtonStates[i] != lastRegularButtonStates[i]) {
      return true;
    }
  }
  // Check for special button changes
  if (d8ButtonState != lastD8ButtonState) {
    return true;
  }
  if (rxButtonState != lastRxButtonState) {
    return true;
  }
  if (txButtonState != lastTxButtonState) {
    return true;
  }
  return false;
}
void updateHistory() {
  for (int i = 0; i < NUM_REGULAR_BUTTONS; i++) {
    lastRegularButtonStates[i] = regularButtonStates[i];
  }
  lastD8ButtonState = d8ButtonState;
  lastRxButtonState = rxButtonState;
  lastTxButtonState = txButtonState;
 
  // No need to update joystick history as hasChanged is computed per read
}
void printConnectionStatus() {
#ifdef DEBUG
  static unsigned long lastStatusTime = 0;
  if (millis() - lastStatusTime > 10000) { // Every 10 seconds
    Serial.println("--- Connection Status ---");
    Serial.printf("Receiver 1 Connected: %s\n", txStats1.isConnected ? "✓ YES" : "✗ NO");
    Serial.printf("Receiver 1 Success Rate: %.1f%%\n",
                  txStats1.totalSent > 0 ?
                  (float)(txStats1.totalSent - txStats1.totalFailed) / txStats1.totalSent * 100 : 0);
    Serial.printf("Receiver 2 Connected: %s\n", txStats2.isConnected ? "✓ YES" : "✗ NO");
    Serial.printf("Receiver 2 Success Rate: %.1f%%\n",
                  txStats2.totalSent > 0 ?
                  (float)(txStats2.totalSent - txStats2.totalFailed) / txStats2.totalSent * 100 : 0);
    Serial.println("------------------------");
    lastStatusTime = millis();
  }
#endif
}
void loop() {
  // Read all inputs
  readJoystickStates();
  readButtonStates();
  // Determine if active
  bool isActive = hasButtonActivity() || hasJoystickActivity();
  bool shouldTransmit = false;
  if (isActive) {
    shouldTransmit = hasDataChanged() || (millis() - lastTransmissionTime >= TRANSMISSION_INTERVAL);
  } else if (wasActive && hasDataChanged()) {
    // Send final idle packet only if there's a change (e.g., release)
    shouldTransmit = true;
  }
  if (shouldTransmit) {
    transmitData();
    lastTransmissionTime = millis();
    updateHistory();
  }
  wasActive = isActive;
  // Clear all selection pins to prevent interference
  clearAllSelectionPins();
  // Print connection status periodically
  printConnectionStatus();
  // Short delay to prevent overwhelming the ESP (adjusted for faster response)
  delay(2);
}
