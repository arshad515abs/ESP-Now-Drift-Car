# Wiring and Connections

This document follows the pin assignments in the two supplied sketches. It distinguishes direct pin assignments from parts of the transmitter's external joystick-selection circuit that are not described in the code.

## 1. Transmitter — ESP8266 NodeMCU

### Shared analog joystick reading

The transmitter reads four joystick axes sequentially through one ADC input. Its GPIO selection signals are:

| Code signal | NodeMCU pin | ESP8266 GPIO | Purpose in sketch |
|---|---:|---:|---|
| `JOY1_X_SELECT` | D2 | GPIO4 | Select Joystick 1 X reading |
| `JOY1_Y_SELECT` | D5 | GPIO14 | Select Joystick 1 Y reading |
| `JOY2_X_SELECT` | D0 | GPIO16 | Select Joystick 2 X reading |
| `JOY2_Y_SELECT` | D7 | GPIO13 | Select Joystick 2 Y reading |
| `ANALOG_INPUT` | A0 | ADC | Shared analog measurement input |

**Important:** These four select pins are configured as digital outputs and driven HIGH one at a time. The sketch does not show how the joystick analog outputs are electrically routed to A0. The joystick modules' VRx/VRy outputs must reach A0 through the external analog selection/multiplexer circuit used in the physical controller. Do not connect VRx/VRy directly to D2/D5/D0/D7. Confirm the actual circuit and its switching truth table before wiring; the code alone is insufficient to reconstruct it.

For ordinary joystick modules, connect their VCC and GND according to the module's rated supply, and route VRx/VRy through the intended analog switching circuit. The joystick SW pins are not read by this sketch unless separately wired to one of the defined button inputs.

### Buttons

| Button name in code | NodeMCU pin | ESP8266 GPIO | Electrical mode |
|---|---:|---:|---|
| Button 1 | D1 | GPIO5 | `INPUT_PULLUP`, active LOW |
| Button 2 | D3 | GPIO0 | `INPUT_PULLUP`, active LOW |
| Button 3 | D4 | GPIO2 | `INPUT_PULLUP`, active LOW |
| Button 4 | D6 | GPIO12 | `INPUT_PULLUP`, active LOW |
| Special button | D8 | GPIO15 | `INPUT`, external hardware pull-down, active HIGH |
| RX button | RX | GPIO3 | `INPUT_PULLUP`, active LOW after Serial is ended |
| TX button | TX | GPIO1 | `INPUT_PULLUP`, active LOW after Serial is ended |

For the four pull-up buttons and RX/TX buttons, the switch is read as pressed when it connects the pin to GND. D8 is different: the sketch expects external pull-down hardware and reads HIGH when pressed. Do not add conflicting pull-ups/pull-downs.

**Boot warning:** D3/GPIO0, D4/GPIO2 and D8/GPIO15 are ESP8266 boot-strap pins. Their levels during reset matter. A button or external circuit holding one at the wrong level may stop the board from booting. RX/TX are also serial pins; the sketch calls `Serial.end()` before using them as buttons.

## 2. Receiver — ESP8266 NodeMCU

| Function | NodeMCU pin | ESP8266 GPIO | Connection |
|---|---:|---:|---|
| Motor PWM | D4 | GPIO2 | PWM/control input of motor-driver channel as supported by that module |
| Extra PWM | D5 | GPIO14 | Second PWM/control signal; activated by transmitter D4 button |
| Steering servo signal | D3 | GPIO0 | Servo signal wire |
| MPU6050 SDA | D2 | GPIO4 | MPU6050 SDA |
| MPU6050 SCL | D1 | GPIO5 | MPU6050 SCL |
| MRSC gain potentiometer wiper | A0 | ADC | Potentiometer center/wiper |
| MPU direction switch | D6 | GPIO12 | Switch input; `INPUT_PULLUP`, open=normal and switch-to-GND=invert |

### Receiver power and grounds

- Power the ESP8266 from a suitable regulated supply.
- Power the servo from a supply that can handle its current; do not assume the NodeMCU 3.3 V pin can power it.
- Connect receiver ESP8266 GND, MPU6050 GND, servo-supply GND and motor-driver logic GND together where required for signal reference.
- Keep motor current paths appropriately sized and avoid routing motor current through the NodeMCU ground traces.
- Check the MPU6050 breakout's allowed supply voltage and I2C logic levels.

The sketch reads the gain potentiometer with `analogRead(A0)` and maps 0–1023 to 0–100. Check the exact board's A0 voltage range before connecting the potentiometer ends to a supply rail. The wiper must never exceed the ADC's permitted input voltage.

## 3. MOSFET motor-driver module

The supplied module photograph is stored at [`Hardware/mosfet-driver.webp`](Hardware/mosfet-driver.webp).

The photograph shows a small board with two MOSFET packages, two 2-way screw-terminal blocks and small control pads. The exact terminal labels and circuit topology are not legible/known from the photograph alone. Therefore this project does **not** assign motor, supply or signal wires to individual screw terminals based only on appearance.

Before connecting it:

1. Identify the exact module model or read its PCB labels and seller/datasheet pinout.
2. Confirm whether it is a low-side switch, dual-channel switch, H-bridge, or another topology. Do not assume it is an H-bridge.
3. Confirm its motor voltage/current limits, control-input voltage compatibility, and whether it needs a separate logic supply.
4. Connect the receiver's D4 PWM only to the documented PWM/control input for the intended channel. D5 is a second PWM output in the code; use it only if the module's documented second input supports it.
5. Connect motor supply and motor terminals only according to the module's verified pinout. Ensure common ground where the driver design requires it.
6. Test initially with the motor disconnected, then with wheels lifted and a current-limited supply.

### Motor direction limitation in the current receiver code

The receiver calculates the PWM duty cycle from `abs(joy1_y)` and writes it to D4. Positive and negative joystick values are distinguished only in Serial messages. No direction pin is defined or toggled. Consequently, the present code provides a PWM magnitude command, not a complete forward/reverse control interface. A driver that needs separate DIR inputs will require additional direction logic and wiring before reverse can work.

## 4. ESP-NOW setup

The transmitter is configured with two peer MAC addresses:

- `BC:DD:C2:47:BC:77` (receiver 1)
- `1C:C3:AB:B4:A0:5C` (receiver 2)

The receiver sketch registers `OnDataRecv()` and prints its own MAC during setup. Read the receiver's actual MAC from Serial Monitor and ensure the correct address is entered in the transmitter. The data structure in both sketches must remain identical. The transmitter's default `controlMode` is 0 (mirror mode), so both peers receive the same joystick/button packet.

## 5. First-power checklist

- [ ] Verify exact NodeMCU pin labels and board ADC range.
- [ ] Verify the transmitter's analog selection/multiplexer circuit independently.
- [ ] Check boot-strap pin states with all buttons released.
- [ ] Confirm receiver MAC and ESP-NOW channel compatibility.
- [ ] Confirm MOSFET module topology and terminal labels from its datasheet.
- [ ] Test servo with motor power disconnected.
- [ ] Test PWM output with motor disconnected.
- [ ] Test with wheels lifted and current-limited power.
- [ ] Confirm failsafe behavior; receiver timeout is 200 ms and commands zero PWM outputs and centers the steering target.
