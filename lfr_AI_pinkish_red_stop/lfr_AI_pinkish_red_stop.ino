#include <Arduino.h>
#include <EEPROM.h>
#include <Wire.h>
#include "mpu.h"

const float alpha = 0.7;  //TBC
float sensorValues[8];
bool online = false;

MPU6050Raw mpu(Wire);

bool MPUinit = false;

#define kp_turn 9.5
#define kd_turn 0.2
#define MAXSPEED_turning 100

#define BASESPEED_move 100
#define MAXSPEED_move 120
#define MAX_error 200

#define kp_gyroAssist 1.8

#define LEFT -1
#define RIGHT 1
#define UTURN 2

#define APDS9960_ADDRESS 0x39

#define APDS9960_REG_ENABLE 0x80
#define ATIME_REG 0x81
#define APDS9960_REG_CONFIG2 0x90
#define APDS9960_REG_CONFIG3 0x9F
#define APDS9960_REG_CONTROL 0x8F

#define CDATAL 0x94
#define CDATAH 0x95
#define RDATAL 0x96
#define RDATAH 0x97
#define GDATAL 0x98
#define GDATAH 0x99
#define BDATAL 0x9A
#define BDATAH 0x9B

uint16_t clear[2];
uint16_t red[2];
uint16_t green[2];
uint16_t blue[2];

// ---------------- Pin configuration ----------------
const uint8_t SENSOR_PINS[8] = { PA0, PA1, PA2, PA3, PA4, PA5, PA6, PA7 };

// ---------------- Motor driver pin configuration ----------------
const uint8_t PWMR = PB1;
const uint8_t IN1R = PB2;
const uint8_t IN2R = PB5;

const uint8_t STBY = PB4;

const uint8_t IN1L = PB3;
const uint8_t IN2L = PA15;
const uint8_t PWML = PA10;

const uint8_t BTN_STARTSTOP = PB12;
const uint8_t BTN_CALIB = PB13;
const uint8_t LED_PIN = PC13;  // active LOW on most Blackpill boards

int LED_LEFT = PB10;
int LED_RIGHT = PC15;

// ---------------- Tunables ----------------
float Kp = 0.4f;
float Ki = 0.0f;
float Kd = 4.8f;
int baseSpeed = 100;  // 0..255, cruising PWM

const int MAX_SPEED = 150;  // PWM clamp
const uint32_t PWM_FREQ_HZ = 1000;

const uint32_t CALIB_DURATION_MS = 5000;
const uint32_t STATUS_INTERVAL_MS = 300;

const int TURN_FWD_SPEED = 75;
const int TURN_PIVOT_SPEED = 100;  // tune this
const int TURN_LINE_THRESH = 750;

// ---------------- EEPROM ----------------
const uint32_t EEPROM_MAGIC = 0xABCD1234;
const int EEPROM_ADDR = 0;

struct EepromData {
  uint32_t magic;
  int sensorMin[8];
  int sensorMax[8];
  float Kp;
  float Ki;
  float Kd;
  int baseSpeed;
};

// ---------------- State ----------------
enum RobotState {
  CALIBRATING,
  IDLE,
  RUNNING,
  FAULT,
  RED_STOP
};
RobotState state = IDLE;

bool calibrated = false;
bool sensorFault = false;  // latched once an APDS9960/TCA9548A I2C call fails
bool redDetected = false;
bool redStopLatched = false;

int faultCode = -1;

int sensorMin[8];
int sensorMax[8];

float integral = 0;
float lastError = 0;
int32_t lastPosition = 3500;

uint32_t bootTime = 0;
uint32_t lastStatusPrint = 0;
uint32_t lastDebugPrint = 0;
const uint32_t DEBUG_INTERVAL_MS = 100;

// Suppress green-path detection for 3 seconds after any green path is detected.
uint32_t lastGreenPathDetection = 0;
bool greenPathCooldownActive = false;
const uint32_t GREEN_PATH_COOLDOWN_MS = 3000;

bool lastStartBtn = HIGH;
bool lastCalibBtn = HIGH;

// forward declarations
void resetCalibrationBounds();
void runCalibrationStep(uint32_t now);
void finishCalibration();
void handleStartStopButton();
void handleCalibButton();
void startCalibration();
int linePosition();
void lineFollowStep();
void setMotor(uint8_t pinPWM, uint8_t pinIN1, uint8_t pinIN2, int speed);
void stopMotors();
void turnBot(int degrees, int direction);
void delayWithSensorUpdate(int ms);
void initMPU();
void loadFromEEPROM();
void saveToEEPROM();
void printCurrentValues();
void handleSerialCommands();

bool TCA9548A(uint8_t bus);
bool writeRegister(uint8_t reg, uint8_t value);
// bool readcolor(uint8_t _register, int &outVal);
bool readAllColors(uint16_t *colors);
bool initAPDScolor(uint8_t channel);
bool isGreen(int Rn, int Gn, int Bn);
bool isRed(int Rn, int Gn, int Bn);
void stopForRed();
int returnGreenPath();
void turnLeft();
void turnRight();
void uTurn();

static const uint8_t NICLA = 0x42;

bool readNicla(uint16_t &mm, uint8_t &n, uint16_t &x, uint16_t &y) {
  if (Wire.requestFrom(NICLA, (uint8_t)7) != 7) return false;
  uint8_t b[7];
  for (uint8_t i = 0; i < 7; i++) b[i] = Wire.read();
  mm = b[0] | (b[1] << 8);
  n = b[2];
  x = b[3] | (b[4] << 8);
  y = b[5] | (b[6] << 8);
  return true;
}

void printResetCause(uint32_t f) {
  Serial.print("RESET CAUSE:");
  if (f & RCC_CSR_BORRSTF) Serial.print(" BOR/POR");
  if (f & RCC_CSR_PORRSTF) Serial.print(" POR");
  if (f & RCC_CSR_PINRSTF) Serial.print(" NRST-pin");
  if (f & RCC_CSR_SFTRSTF) Serial.print(" software");
  if (f & RCC_CSR_IWDGRSTF) Serial.print(" IWDG");
  if (f & RCC_CSR_WWDGRSTF) Serial.print(" WWDG");
  Serial.println();
}

void detectObstacle() {
  // stopMotors();
  uint16_t mm, x, y;
  uint8_t n;
  bool _nicla = readNicla(mm, n, x, y);
  if (mm < 85) {
    stopMotors();
    turnBot(90, RIGHT);
    delayWithSensorUpdate(100);
    setMotor(PWML, IN1L, IN2L, TURN_FWD_SPEED);
    setMotor(PWMR, IN1R, IN2R, TURN_FWD_SPEED);
    delayWithSensorUpdate(800);
    stopMotors();
    turnBot(90, LEFT);
    setMotor(PWML, IN1L, IN2L, TURN_FWD_SPEED);
    setMotor(PWMR, IN1R, IN2R, TURN_FWD_SPEED);
    delayWithSensorUpdate(1600);
    stopMotors();
    turnBot(90, LEFT);
    setMotor(PWML, IN1L, IN2L, TURN_FWD_SPEED);
    setMotor(PWMR, IN1R, IN2R, TURN_FWD_SPEED);
    delayWithSensorUpdate(200);
    setMotor(PWML, IN1L, IN2L, TURN_FWD_SPEED);
    setMotor(PWMR, IN1R, IN2R, TURN_FWD_SPEED);
    bool IRdetected = false;
    while (!IRdetected) {
      readIR();
      for (int i = 0; i < 8; i++) {
        if (sensorValues[i] > 300) {
          IRdetected = true;
        }
      }
    }
    turnBot(20, RIGHT);
    setMotor(PWML, IN1L, IN2L, TURN_FWD_SPEED);
    setMotor(PWMR, IN1R, IN2R, TURN_FWD_SPEED);
    delayWithSensorUpdate(50);
  }
}

// ---------------- Setup ----------------
void setup() {

  uint32_t resetFlags = RCC->CSR;  // read first
  RCC->CSR |= RCC_CSR_RMVF;        // clear flags so the next reset is unambiguous
  Serial.begin(115200);

  for (uint8_t i = 0; i < 8; i++) pinMode(SENSOR_PINS[i], INPUT_ANALOG);
  analogReadResolution(12);

  pinMode(BTN_STARTSTOP, INPUT_PULLUP);
  pinMode(BTN_CALIB, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);  // off (active low)

  // Motor driver pins
  pinMode(PWMR, OUTPUT);
  pinMode(IN1R, OUTPUT);
  pinMode(IN2R, OUTPUT);

  pinMode(STBY, OUTPUT);
  // Disable motor driver
  digitalWrite(STBY, LOW);

  pinMode(IN1L, OUTPUT);
  pinMode(IN2L, OUTPUT);
  pinMode(PWML, OUTPUT);

  analogWriteResolution(8);
  analogWriteFrequency(PWM_FREQ_HZ);

  stopMotors();
  resetCalibrationBounds();
  loadFromEEPROM();

  // Wire.setSDA(PB9);
  // Wire.setSCL(PB8);
  Wire.setClock(100000);
  Wire.begin();

  pinMode(PB0, OUTPUT);
  pinMode(LED_RIGHT, OUTPUT);
  pinMode(LED_LEFT, OUTPUT);
  digitalWrite(LED_RIGHT, LOW);
  for (int i = 0; i < 10; i++) {
    digitalWrite(LED_RIGHT, HIGH);
    delayWithSensorUpdate(20);
    digitalWrite(LED_RIGHT, LOW);
    digitalWrite(LED_LEFT, HIGH);
    delayWithSensorUpdate(20);
    digitalWrite(LED_LEFT, LOW);
  }

  digitalWrite(STBY, HIGH);
  while (0) {
    if (!digitalRead(BTN_STARTSTOP)) {
      setMotor(PWML, IN1L, IN2L, 255);
      setMotor(PWMR, IN1R, IN2R, 100);
    } else if (!digitalRead(BTN_CALIB)) {
      stopMotors();
    } else {
      setMotor(PWML, IN1L, IN2L, 0);
      setMotor(PWMR, IN1R, IN2R, 0);
    }
  }

  bool initOk = true;
  initOk &= initAPDScolor(0);
  initOk &= initAPDScolor(1);
  if (!initOk) {
    Serial.println("[SETUP] WARNING: APDS9960 init failed on one or both channels.");
    sensorFault = true;
    faultCode = 1;
  }

  delayWithSensorUpdate(200);
  Serial.println("[SETUP] Sensor pins:  A0-A7 -> PA0-PA7");
  Serial.println("[SETUP] Motor pins:   L_IN1=PB4 L_IN2=PB5 R_IN1=PB8 R_IN2=PB9");
  Serial.println("[SETUP] Button pins:  START/STOP=PB12  CALIBRATE=PB3");
  Serial.println("[SETUP] Motors stopped.");
  if (calibrated) {
    Serial.println("[SETUP] Loaded valid calibration + tuning from EEPROM.");
  } else {
    Serial.println("[SETUP] No valid EEPROM data found. Press CALIBRATE before running.");
  }
  Serial.println("Type 'help' for tuning commands (only while IDLE).");


  bool _state = false;
  while (digitalRead(BTN_STARTSTOP)) {
    // Serial.println("waiting....");
    printResetCause(resetFlags);
    digitalWrite(LED_RIGHT, _state);
    digitalWrite(LED_LEFT, _state);
    _state = !_state;
    delayWithSensorUpdate(50);
  }
  digitalWrite(LED_RIGHT, LOW);
  digitalWrite(LED_LEFT, LOW);
  initMPU();
  delayWithSensorUpdate(100);
  digitalWrite(PB0, HIGH);

  // Enable motor driver
  digitalWrite(STBY, HIGH);

  if (sensorFault) {
    Serial.println("[FAULT] Starting in FAULT state due to APDS9960 init failure.");
    state = FAULT;
  }

  while (0) {
    uint16_t mm, x, y;
    uint8_t n;

    uint32_t t0 = micros();
    bool _nicla = readNicla(mm, n, x, y);
    uint32_t dt = micros() - t0;

    Serial.print(mm);
    Serial.print("  ok=");
    Serial.print(_nicla);
    Serial.print("  time=");
    Serial.print(dt);
    Serial.println(" us");
  }
}

// ---------------- Main loop ----------------
void loop() {
  uint32_t now = millis();

  switch (state) {
    case CALIBRATING:
      runCalibrationStep(now);
      break;

    case IDLE:
      stopMotors();
      digitalWrite(LED_PIN, HIGH);  // off
      handleStartStopButton();
      handleCalibButton();
      handleSerialCommands();
      break;

    case RUNNING:
      digitalWrite(LED_PIN, LOW);  // on while running
      handleStartStopButton();
      handleCalibButton();
      if (state == RUNNING) lineFollowStep();
      break;

    case FAULT:
      stopMotors();
      // Non-blocking indefinite blink -- board stays responsive, but only a
      // reset/power-cycle clears sensorFault and leaves this state.
      digitalWrite(LED_PIN, ((now / 200) % 2 == 0) ? LOW : HIGH);
      if ((now / 200) % 2 == 0) {
        Serial.println(faultCode, DEC);
      }
      break;

    case RED_STOP:
      // Red stop is latched. The robot stays stopped until the STM32 resets.
      stopMotors();
      digitalWrite(LED_PIN, ((now / 200) % 2 == 0) ? LOW : HIGH);
      digitalWrite(LED_LEFT, HIGH);
      digitalWrite(LED_RIGHT, HIGH);
      break;
  }
}

// ---------------- Start/Stop button ----------------
void handleStartStopButton() {
  bool reading = digitalRead(BTN_STARTSTOP);

  if (reading != lastStartBtn) {
    lastStartBtn = reading;
    if (reading == LOW) {
      Serial.println("[BTN] START/STOP pressed.");
      if (state == RUNNING) {
        Serial.println("[STATE] RUNNING -> IDLE (stopping motors)");
        state = IDLE;
        stopMotors();
      } else if (state == IDLE) {
        if (!calibrated) {
          Serial.println("[WARN] Not calibrated yet -- press CALIBRATE first.");
        } else if (sensorFault) {
          Serial.println("[WARN] Sensor fault latched -- reset the board first.");
        } else {
          integral = 0;
          lastError = 0;
          Serial.println("[STATE] IDLE -> RUNNING (PID reset)");
          state = RUNNING;
        }
      }
    }
  }
}

// ---------------- Calibrate button ----------------
void handleCalibButton() {
  bool reading = digitalRead(BTN_CALIB);

  if (reading != lastCalibBtn) {
    lastCalibBtn = reading;
    if (reading == LOW) {
      Serial.println("[BTN] CALIBRATE pressed.");
      stopMotors();
      startCalibration();
    }
  }
}

void startCalibration() {
  resetCalibrationBounds();
  bootTime = millis();
  lastStatusPrint = 0;
  Serial.println("[STATE] -> CALIBRATING");
  Serial.println("Calibration starting now. Move robot over line for 5 seconds...");
  state = CALIBRATING;
}

// ---------------- Calibration ----------------
void resetCalibrationBounds() {
  for (uint8_t i = 0; i < 8; i++) {
    sensorMin[i] = 4095;
    sensorMax[i] = 0;
  }
}

void runCalibrationStep(uint32_t now) {
  digitalWrite(LED_PIN, ((now / 100) % 2 == 0) ? LOW : HIGH);

  for (uint8_t i = 0; i < 8; i++) {
    int v = analogRead(SENSOR_PINS[i]);
    if (v < sensorMin[i]) sensorMin[i] = v;
    if (v > sensorMax[i]) sensorMax[i] = v;
  }

  if (now - lastStatusPrint >= STATUS_INTERVAL_MS) {
    lastStatusPrint = now;
    Serial.print("Calibrating...  ");
    for (uint8_t i = 0; i < 8; i++) {
      Serial.print("S");
      Serial.print(i);
      Serial.print(':');
      Serial.print(sensorMin[i]);
      Serial.print('-');
      Serial.print(sensorMax[i]);
      Serial.print("  ");
    }
    Serial.println();
  }

  if (now - bootTime >= CALIB_DURATION_MS) {
    finishCalibration();
  }
}

void finishCalibration() {
  bool ok = true;
  for (uint8_t i = 0; i < 8; i++) {
    if (sensorMax[i] - sensorMin[i] < 50) ok = false;
  }

  Serial.println();
  Serial.println("=== Calibration complete ===");
  for (uint8_t i = 0; i < 8; i++) {
    Serial.print("S");
    Serial.print(i);
    Serial.print(": min=");
    Serial.print(sensorMin[i]);
    Serial.print("  max=");
    Serial.print(sensorMax[i]);
    Serial.print("  range=");
    Serial.println(sensorMax[i] - sensorMin[i]);
  }
  Serial.println(ok ? "Calibration OK." : "WARNING: low contrast on some sensors!");
  calibrated = ok;

  if (ok) {
    saveToEEPROM();
    Serial.println("Calibration saved to EEPROM.");
  } else {
    Serial.println("Not saved (calibration failed contrast check). Try again.");
  }

  Serial.println("Press START/STOP button to begin line following.");
  Serial.println("=============================");

  digitalWrite(LED_PIN, HIGH);
  Serial.println("[STATE] CALIBRATING -> IDLE");
  state = IDLE;
}

// ---------------- EEPROM ----------------
void loadFromEEPROM() {
  EepromData data;
  uint8_t *p = (uint8_t *)&data;

  eeprom_buffer_fill();
  for (uint16_t i = 0; i < sizeof(EepromData); i++) {
    p[i] = eeprom_buffered_read_byte(EEPROM_ADDR + i);
  }

  if (data.magic != EEPROM_MAGIC) {
    calibrated = false;
    return;
  }

  for (uint8_t i = 0; i < 8; i++) {
    sensorMin[i] = data.sensorMin[i];
    sensorMax[i] = data.sensorMax[i];
  }
  Kp = data.Kp;
  Ki = data.Ki;
  Kd = data.Kd;
  baseSpeed = data.baseSpeed;
  calibrated = true;
}

void saveToEEPROM() {
  EepromData data;
  data.magic = EEPROM_MAGIC;
  for (uint8_t i = 0; i < 8; i++) {
    data.sensorMin[i] = sensorMin[i];
    data.sensorMax[i] = sensorMax[i];
  }
  data.Kp = Kp;
  data.Ki = Ki;
  data.Kd = Kd;
  data.baseSpeed = baseSpeed;

  uint8_t *p = (uint8_t *)&data;
  uint32_t start = millis();

  eeprom_buffer_fill();
  for (uint16_t i = 0; i < sizeof(EepromData); i++) {
    eeprom_buffered_write_byte(EEPROM_ADDR + i, p[i]);
  }
  eeprom_buffer_flush();

  Serial.print("[EEPROM] Save took ");
  Serial.print(millis() - start);
  Serial.println(" ms");
}

// ---------------- Serial tuning commands (IDLE only) ----------------
void printCurrentValues() {
  Serial.println("---- Current values ----");
  Serial.print("Kp = ");
  Serial.println(Kp, 4);
  Serial.print("Ki = ");
  Serial.println(Ki, 4);
  Serial.print("Kd = ");
  Serial.println(Kd, 4);
  Serial.print("baseSpeed = ");
  Serial.println(baseSpeed);
  Serial.print("Calibrated = ");
  Serial.println(calibrated ? "yes" : "no");
  Serial.print("SensorFault = ");
  Serial.println(sensorFault ? "yes (RESET REQUIRED)" : "no");
  Serial.println("Calibration (min-max per sensor):");
  for (uint8_t i = 0; i < 8; i++) {
    Serial.print("  S");
    Serial.print(i);
    Serial.print(": min=");
    Serial.print(sensorMin[i]);
    Serial.print("  max=");
    Serial.print(sensorMax[i]);
    Serial.print("  range=");
    Serial.println(sensorMax[i] - sensorMin[i]);
  }
  Serial.println("-------------------------");
}

void printHelp() {
  Serial.println("Commands (IDLE only):");
  Serial.println("show          - print current Kp/Ki/Kd/baseSpeed/calib/fault status + calibration values");
  Serial.println("kp <value>    - set Kp");
  Serial.println("ki <value>    - set Ki");
  Serial.println("kd <value>    - set Kd");
  Serial.println("speed <value> - set base speed (0-255)");
  Serial.println("save          - save current Kp/Ki/Kd/baseSpeed to EEPROM");
  Serial.println("help          - show this list");
}

void handleSerialCommands() {
  if (!Serial.available()) return;

  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;

  if (state != IDLE) {
    Serial.println("[WARN] Tuning commands only work while IDLE (stop the robot first).");
    return;
  }

  int spaceIdx = line.indexOf(' ');
  String cmd = (spaceIdx == -1) ? line : line.substring(0, spaceIdx);
  String argStr = (spaceIdx == -1) ? "" : line.substring(spaceIdx + 1);
  cmd.toLowerCase();

  if (cmd == "show") {
    printCurrentValues();
  } else if (cmd == "help") {
    printHelp();
  } else if (cmd == "save") {
    saveToEEPROM();
    Serial.println("Saved current Kp/Ki/Kd/baseSpeed (+ existing calibration) to EEPROM.");
  } else if (cmd == "kp") {
    Kp = argStr.toFloat();
    Serial.print("Kp set to ");
    Serial.println(Kp, 4);
  } else if (cmd == "ki") {
    Ki = argStr.toFloat();
    Serial.print("Ki set to ");
    Serial.println(Ki, 4);
  } else if (cmd == "kd") {
    Kd = argStr.toFloat();
    Serial.print("Kd set to ");
    Serial.println(Kd, 4);
  } else if (cmd == "speed") {
    baseSpeed = constrain(argStr.toInt(), 0, MAX_SPEED);
    Serial.print("baseSpeed set to ");
    Serial.println(baseSpeed);
  } else {
    Serial.print("Unknown command: ");
    Serial.println(cmd);
    Serial.println("Type 'help' for the command list.");
  }
}

// ---------------- Line reading + PID ----------------


int linePosition() {
  int returnValue = 0;
  online = false;
  int avg = 0;
  int sum = 0;
  for (int i = 0; i < 8; i++) {
    int raw = analogRead(SENSOR_PINS[i]);
    raw = map(raw, sensorMin[i], sensorMax[i], 0, 1000);
    raw -= 200;
    raw = constrain(raw, 0, 800);
    sensorValues[i] = raw;
    // sensorValues[i] = alpha * sensorValues[i] + (1 - alpha) * raw;
    if (sensorValues[i] > 350) online = true;  //TBC
    avg += sensorValues[i] * i * 800;
    sum += sensorValues[i];
  }

  if (!online) {
    // if (lastPosition > 3500)
    //   returnValue = 7000;
    // else
    //   returnValue = 0;
    if (lastPosition > 3600)
      returnValue = 5600;
    else if (lastPosition < 2000)
      returnValue = 0;
    else
      returnValue = 2800;
  } else {
    lastPosition = avg / sum;
    returnValue = lastPosition;
  }
  return returnValue;
}

void readIR() {
  for (int i = 0; i < 8; i++) {
    int raw = analogRead(SENSOR_PINS[i]);

    raw = map(raw, sensorMin[i], sensorMax[i], 0, 1000);
    raw -= 200;
    raw = constrain(raw, 0, 800);
    sensorValues[i] = raw;
    // sensorValues[i] = alpha * sensorValues[i] + (1 - alpha) * raw;
  }
}

void lineFollowStep() {
  // mpu.update(MPU_GYRO);
  // mpu.resetAngleZ();
  int position = linePosition();
  int greenPath = returnGreenPath();

  // Stop immediately if an APDS9960 reading failed.
  if (sensorFault) {
    stopMotors();
    Serial.println("[FAULT] APDS9960 read failure -- entering FAULT state.");
    state = FAULT;
    return;
  }

  // Either color sensor detecting pinkish red stops the robot.
  if (redDetected || redStopLatched) {
    stopForRed();
    return;
  }

  detectObstacle();

  float error = (float)(2800 - position);

  integral += error;
  integral = constrain(integral, -50000, 50000);
  float derivative = error - lastError;
  lastError = error;

  float output = Kp * error + Ki * integral + Kd * derivative;

  // Original PID motor-speed calculation
  int leftSpeed = baseSpeed - (int)output;
  int rightSpeed = baseSpeed + (int)output;

  leftSpeed = constrain(leftSpeed, -MAX_SPEED, MAX_SPEED);
  rightSpeed = constrain(rightSpeed, -MAX_SPEED, MAX_SPEED);

  setMotor(PWML, IN1L, IN2L, leftSpeed);
  setMotor(PWMR, IN1R, IN2R, rightSpeed);

  int THRESHOLD_INTERSECTION = 450;

  readIR();

  bool left_black = true;
  bool right_black = true;

  // First reading
  for (int i = 0; i < 8; i++) {
    if (sensorValues[i] < THRESHOLD_INTERSECTION) {
      if (i < 4) left_black = false;
      else right_black = false;
    }
  }

  if (left_black or right_black) {
    stopMotors();
    delayWithSensorUpdate(100);
    greenPath = returnGreenPath();

    if (sensorFault) {
      stopMotors();
      Serial.println("[FAULT] APDS9960 read failure -- entering FAULT state.");
      state = FAULT;
      return;
    }

    if (redDetected || redStopLatched) {
      stopForRed();
      return;
    }

    switch (greenPath) {
      case 2:
        for (int i = 0; i < 2; i++) {
          digitalWrite(LED_RIGHT, HIGH);
          digitalWrite(LED_LEFT, HIGH);
          delayWithSensorUpdate(200);
          digitalWrite(LED_RIGHT, LOW);
          digitalWrite(LED_LEFT, LOW);
          delayWithSensorUpdate(200);
        }
        delayWithSensorUpdate(200);
        turnBot(180, RIGHT);
        delayWithSensorUpdate(100);
        break;
      case 1:
        digitalWrite(LED_RIGHT, HIGH);
        delayWithSensorUpdate(100);
        digitalWrite(LED_RIGHT, LOW);
        delayWithSensorUpdate(100);
        setMotor(PWML, IN1L, IN2L, TURN_FWD_SPEED);
        setMotor(PWMR, IN1R, IN2R, TURN_FWD_SPEED);
        delayWithSensorUpdate(200);
        turnRight();
        delayWithSensorUpdate(100);
        break;
      case -1:
        digitalWrite(LED_LEFT, HIGH);
        delayWithSensorUpdate(100);
        digitalWrite(LED_LEFT, LOW);
        delayWithSensorUpdate(100);
        setMotor(PWML, IN1L, IN2L, TURN_FWD_SPEED);
        setMotor(PWMR, IN1R, IN2R, TURN_FWD_SPEED);
        delayWithSensorUpdate(200);
        turnLeft();
        delayWithSensorUpdate(100);
        break;
      default:
        setMotor(PWML, IN1L, IN2L, TURN_FWD_SPEED);
        setMotor(PWMR, IN1R, IN2R, TURN_FWD_SPEED);
        delayWithSensorUpdate(50);
        break;
    }
  }

  uint32_t now = millis();
  if (now - lastDebugPrint >= DEBUG_INTERVAL_MS) {
    lastDebugPrint = now;
    String x = "";
    x += (String)error + "," + (String)online + "," + (String)greenPath + ",";
    for (int i = 0; i < 7; i++)
      x += (String)sensorValues[i] + ",";
    x += (String)sensorValues[7];
    Serial.println(x);
  }
}

// ---------------- Motor driver ----------------
// speed: -MAX_SPEED to +MAX_SPEED
// Positive = forward, negative = reverse
void setMotor(uint8_t pinPWM,
              uint8_t pinIN1,
              uint8_t pinIN2,
              int speed) {

  speed = constrain(speed, -MAX_SPEED, MAX_SPEED);

  if (speed > 0) {
    digitalWrite(pinIN1, HIGH);
    digitalWrite(pinIN2, LOW);
    analogWrite(pinPWM, speed);
  } else if (speed < 0) {
    digitalWrite(pinIN1, LOW);
    digitalWrite(pinIN2, HIGH);
    analogWrite(pinPWM, -speed);
  } else {
    analogWrite(pinPWM, 0);
    digitalWrite(pinIN1, LOW);
    digitalWrite(pinIN2, LOW);
  }
}

void stopMotors() {
  analogWrite(PWMR, 0);
  analogWrite(PWML, 0);

  digitalWrite(IN1R, HIGH);
  digitalWrite(IN2R, HIGH);
  digitalWrite(IN1L, HIGH);
  digitalWrite(IN2L, HIGH);

  digitalWrite(STBY, HIGH);
}

// ---------------- I2C / APDS9960 ----------------
// bool TCA9548A(uint8_t bus) {
//   uint8_t err;
//   bool retried = false;
//   do {
//     if (retried) stopMotors();
//     Wire.beginTransmission(0x70);
//     Wire.write(1 << bus);
//     err = Wire.endTransmission(true);

//     if (err != 0) {
//       delay(10);
//     }
//     retried = true;
//   } while (err != 0);

//   return true;
// }

// Never returns. Motors off, LEDs alternate indefinitely.
void tcaFaultHalt() {
  stopMotors();
  digitalWrite(STBY, LOW);  // disable the motor driver completely
  sensorFault = true;
  faultCode = 2;

  while (true) {
    digitalWrite(LED_LEFT, HIGH);
    digitalWrite(LED_RIGHT, LOW);
    delay(150);
    digitalWrite(LED_LEFT, LOW);
    digitalWrite(LED_RIGHT, HIGH);
    delay(150);
  }
}

bool TCA9548A(uint8_t bus) {
  const uint8_t MAX_TRIES = 3;

  for (uint8_t attempt = 0; attempt < MAX_TRIES; attempt++) {
    Wire.beginTransmission(0x70);
    Wire.write(1 << bus);
    if (Wire.endTransmission(true) == 0) {
      return true;  // mux acknowledged
    }
    stopMotors();  // keep the robot still while retrying
    delay(5);
  }

  tcaFaultHalt();  // all retries failed, never returns
  return false;    // unreachable, keeps the compiler happy
}


bool writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(APDS9960_ADDRESS);
  Wire.write(reg);
  Wire.write(value);
  uint8_t err = Wire.endTransmission(true);
  if (err != 0) {
    sensorFault = true;
    faultCode = 3;
    return false;
  }
  return true;
}

bool readAllColors(uint16_t *colors) {
  uint8_t data[8];

  Wire.beginTransmission(APDS9960_ADDRESS);
  Wire.write(CDATAL);

  if (Wire.endTransmission(true) != 0) {
    return false;
  }

  uint8_t received = Wire.requestFrom(APDS9960_ADDRESS, (uint8_t)8);

  if (received != 8) {
    return false;
  }

  for (uint8_t i = 0; i < 8; i++) {
    data[i] = Wire.read();
  }

  // Convert low/high byte pairs
  colors[0] = ((uint16_t)data[1] << 8) | data[0];  // Clear
  colors[1] = ((uint16_t)data[3] << 8) | data[2];  // Red
  colors[2] = ((uint16_t)data[5] << 8) | data[4];  // Green
  colors[3] = ((uint16_t)data[7] << 8) | data[6];  // Blue

  return true;
}

bool initAPDScolor(uint8_t channel) {
  bool ok = true;
  ok &= TCA9548A(channel);
  delayWithSensorUpdate(20);
  ok &= writeRegister(APDS9960_REG_ENABLE, 0x03);
  ok &= writeRegister(ATIME_REG, 0xF6);
  ok &= writeRegister(APDS9960_REG_CONTROL, 0x01);
  delayWithSensorUpdate(50);
  return ok;
}

bool isGreen(int Rn, int Gn, int Bn) {
  return (Gn - Rn >= 20) && (abs(Gn - Bn) <= 15);
}

// Starting threshold for pinkish red. Tune after checking live readings.
bool isRed(int Rn, int Gn, int Bn) {
  return (Rn >= 30) &&
         (Rn > Gn + 5) &&
         (Rn > Bn + 5);
}

void stopForRed() {
  if (!redStopLatched) {
    redStopLatched = true;
    state = RED_STOP;
    integral = 0;
    lastError = 0;
    stopMotors();
    digitalWrite(LED_LEFT, HIGH);
    digitalWrite(LED_RIGHT, HIGH);
    Serial.println("[RED STOP] Pinkish red detected by an APDS9960 sensor.");
    Serial.println("[RED STOP] Motors stopped. Reset the STM32 to run again.");
  }
}

int returnGreenPath() {
  uint16_t color[4];

  // Read APDS9960 sensor 0 through TCA9548A channel 0.
  if (!TCA9548A(0) || !readAllColors(color)) {
    sensorFault = true;
    faultCode = 4;
    return 0;
  }

  clear[0] = color[0];
  red[0] = color[1];
  green[0] = color[2];
  blue[0] = color[3];

  // Read APDS9960 sensor 1 through TCA9548A channel 1.
  if (!TCA9548A(1) || !readAllColors(color)) {
    sensorFault = true;
    faultCode = 4;
    return 0;
  }

  clear[1] = color[0];
  red[1] = color[1];
  green[1] = color[2];
  blue[1] = color[3];

  // Normalize RGB values using floating-point division.
  float sum[2] = {
    (float)red[0] + green[0] + blue[0],
    (float)red[1] + green[1] + blue[1]
  };

  if (sum[0] <= 0.0f || sum[1] <= 0.0f) {
    sensorFault = true;
    faultCode = 4;
    return 0;
  }

  int Rn[2] = {
    (int)(100.0f * red[0] / sum[0]),
    (int)(100.0f * red[1] / sum[1])
  };

  int Gn[2] = {
    (int)(100.0f * green[0] / sum[0]),
    (int)(100.0f * green[1] / sum[1])
  };

  int Bn[2] = {
    (int)(100.0f * blue[0] / sum[0]),
    (int)(100.0f * blue[1] / sum[1])
  };

  // Red from either sensor is enough to stop the robot.
  bool redSeen[2] = {
    isRed(Rn[0], Gn[0], Bn[0]),
    isRed(Rn[1], Gn[1], Bn[1])
  };
  redDetected = redSeen[0] || redSeen[1];

  // Keep the original green-path detection.
  bool grn[2] = {
    isGreen(Rn[0], Gn[0], Bn[0]),
    isGreen(Rn[1], Gn[1], Bn[1])
  };

  digitalWrite(LED_RIGHT, grn[0] ? HIGH : LOW);
  digitalWrite(LED_LEFT, grn[1] ? HIGH : LOW);

  if (grn[1] && grn[0]) return 2;
  else if (!grn[1] && !grn[0]) return 0;
  else if (!grn[1] && grn[0]) return 1;
  else return -1;
}

void initMPU() {
  byte status = mpu.begin();
  if (status != 0) {
    Serial.println("ERROR: MPU6050 initialization failed!");
    while (true) {
      delayWithSensorUpdate(100);
    }
  }
  mpu.calcOffsets();
  mpu.resetAngleZ();
  MPUinit = true;
}


// ---------------- Turn maneuvers (sensor-based, pivot-in-place) ----------------
void turnLeft() {
  turnBot(80, LEFT);
  stopMotors();
}

void turnRight() {
  turnBot(80, RIGHT);
  stopMotors();
}

void turnBot(int degrees, int direction) {
  stopMotors();
  delayWithSensorUpdate(50);
  unsigned long timer = 0;
  unsigned long timerExit = 0;
  bool enableExitTimer = false;
  float _p = 0;
  float _d = 0;
  float _pe = 0;

  mpu.resetAngleZ();
  delayWithSensorUpdate(5);

  unsigned long MAX_TIMER = millis();

  while (true) {
    mpu.update(MPU_GYRO);

    if ((millis() - timer) > 10) {
      int error = abs(degrees) - abs(mpu.getAngleZ());
      Serial.println(error);
      if (error <= 0 && !enableExitTimer) {
        enableExitTimer = true;
        timerExit = millis();
      }

      float _ce = error - _pe;
      _pe = error;

      _p = error * kp_turn;
      _d = _ce * kd_turn;

      int drive = _p + _d;

      float turning = MAXSPEED_turning;
      if (turning > 255)
        turning = 255;

      if (drive > turning)
        drive = turning;

      if (drive < -turning)
        drive = -turning;

      int MINSPEED = 55;

      if (drive > -MINSPEED && drive < 0)
        drive = -MINSPEED;

      if (drive < MINSPEED && drive > 0)
        drive = MINSPEED;

      setMotor(PWML, IN1L, IN2L, direction * drive);
      setMotor(PWMR, IN1R, IN2R, -direction * drive);
      if (enableExitTimer) {
        if ((millis() - timerExit) > 200)
          break;
      }

      if ((millis() - MAX_TIMER) > 1900)
        break;

      timer = millis();
    }
  }

  stopMotors();
  mpu.resetAngleZ();
  delayWithSensorUpdate(10);
}


void delayWithSensorUpdate(int ms) {  // only in multiples of 5
  long _curr = millis();
  delay(1);
  while ((millis() - _curr) < ms) {
    if (MPUinit)
      mpu.update(MPU_GYRO);
  }
}
