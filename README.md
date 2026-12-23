# ESP-NOW Drift Car Controller

A two-board ESP8266 RC drift-car controller. The transmitter reads two joysticks and buttons and sends data over ESP-NOW. The receiver controls a steering servo, reads an MPU6050 for MRSC steering correction, and outputs PWM signals for an external MOSFET-based motor driver.

## Repository structure

- `Transmitter/ESP_Now_Transmitter.ino` — original ESP-NOW transmitter sketch.
- `Receiver/Drift_Car_Receiver.ino` — original receiver and drift-controller sketch.
- `CONNECTIONS.md` — wiring tables and hardware cautions.
- `Hardware/mosfet-driver.webp` — photograph supplied with the project.

## Hardware

- 2 × ESP8266 NodeMCU boards
- 2 × 2-axis analog joystick modules
- MPU6050 module
- Steering servo
- MOSFET-based motor driver module
- MRSC gain potentiometer and direction switch
- Suitable regulated logic and motor power supplies

## ESP-NOW peer addresses in the transmitter

- Receiver 1: `BC:DD:C2:47:BC:77`
- Receiver 2: `1C:C3:AB:B4:A0:5C`

These are the addresses currently hard-coded in the transmitter, not independently verified addresses for the receiver board. Confirm the receiver's MAC in Serial Monitor and update the transmitter if necessary. Both ESP8266 devices must use compatible ESP-NOW code and the same Wi-Fi channel.

## Important behavior and safety notes

1. Receiver `processMotorControl()` applies `analogWrite()` to D4/GPIO2 using the absolute throttle magnitude. The sign of the joystick is only printed to Serial. There is no separate direction output in this sketch. A single PWM MOSFET switch cannot provide forward/reverse by itself; do not assume reverse is implemented.
2. The transmitter code selects four joystick axes onto one shared A0 input using D2, D5, D0 and D7. The code does not define the external analog switching circuit. Do not wire joystick wipers to these digital pins. Use the actual external analog multiplexer/switching circuit intended by the original build and verify its datasheet and wiring before powering it.
3. Check the exact NodeMCU board's A0 input range. Bare ESP8266 ADC pins are approximately 0–1.0 V; many NodeMCU boards include an onboard divider and accept a higher A0 voltage. Never assume the range without checking the board.
4. Test with drive wheels lifted, motor supply disconnected during logic checks, and a current-limited motor supply. Verify servo endpoints mechanically before allowing the steering linkage to bind.
5. ESP8266 boot-strap pins require correct startup levels. The transmitter uses D3/GPIO0, D4/GPIO2 and D8/GPIO15 for buttons; attached circuitry or a pressed button can prevent boot if it forces the wrong level. RX/TX are also used as buttons after `Serial.end()` and are unavailable for normal serial use then.

## Uploading

Use the Arduino IDE with an ESP8266 NodeMCU board selection. Upload the transmitter sketch to the handheld controller and the receiver sketch to the car. Required ESP8266 core libraries include WiFi/ESP-NOW, Wire and Servo support.
