# Line-following robot

STM32 Arduino sketch for an eight-sensor line-following robot with two APDS9960 color sensors, MPU6050 gyro-assisted turns, and a Nicla obstacle sensor. Pinkish-red detection stops the robot until reset.

## Files and setup

Open `lfr_AI_pinkish_red_stop/lfr_AI_pinkish_red_stop.ino` in Arduino IDE. Keep `mpu.h` in the same folder. Select the appropriate STM32 board and STM32 Arduino core; the exact board and core version are not specified in the supplied files. Connect the hardware below, upload the sketch, and use the serial monitor at 115200 baud. Hardware and compilation have not been verified.

At startup press the start button, then keep the robot still while the MPU calibrates. Press calibration and move all eight sensors over the line and background for five seconds; then press start to run. Lift the robot for initial motor tests.

## Wiring

Connect analog line sensor outputs S0–S7 to PA0–PA7 respectively. Ensure the sensor outputs are within the board's analog input voltage range.

For a TB6612FNG-style driver:

| STM32 | Driver | Function |
|---|---|---|
| PB1 | PWMA | Right PWM |
| PB2 | AIN1 | Right direction |
| PB5 | AIN2 | Right direction |
| PB3 | BIN1 | Left direction |
| PA15 | BIN2 | Left direction |
| PA10 | PWMB | Left PWM |
| PB4 | STBY | Driver enable |

Connect right motor to A01/A02 and left motor to B01/B02. Supply motor and logic power according to the driver and motor ratings. Connect all grounds together. Swap a motor's wires if its direction is reversed. The sketch's printed startup pin list is outdated; the table follows its pin declarations.

Connect the start/stop button from PB12 to ground and the calibration button from PB13 to ground. Both use internal pull-ups. Left and right indicator LEDs use PB10 and PC15 respectively; use suitable current-limiting resistors and check board pin capabilities. PC13 is assumed to be an active-low onboard LED. PB0 is driven high after MPU initialization, but its external purpose is unspecified.

The sketch uses the board's default `Wire` SDA/SCL pins; explicit PB9/PB8 assignments are commented out. Check the selected board's Arduino core configuration. Connect the TCA9548A, MPU6050, and Nicla device to the main bus. Attach the right APDS9960 to TCA9548A channel 0 and the left APDS9960 to channel 1. Use compatible supply voltages and I²C pull-ups.

| Device | Expected I²C address |
|---|---|
| TCA9548A | 0x70 |
| APDS9960, each channel | 0x39 |
| MPU6050 | 0x68 (AD0 low) |
| Nicla | 0x42 |

The Nicla must be programmed separately to respond with the seven-byte format expected by `readNicla()`. Its firmware is not included.

## Known limitation

`detectObstacle()` checks the distance even when the Nicla read fails, so an uninitialized value can lead to unpredictable motor behavior. Fix this before relying on obstacle detection. The code and hardware should be reviewed and tested for the actual components before operating the robot.
