/*
  MPU6050Raw - minimal raw-I2C MPU6050 driver (no external library)

  API style follows MPU6050_light (rfetick), reduced to:
    begin()          init + gyro/acc full-scale range (up to 2000 dps / 16 g)
    update(mode)     read acc only, gyro only, or both
    resetAngleZ()    zero the integrated gyro-Z angle
    calcOffsets()    average N samples with the board still and flat

  Units: acc in g, gyro in deg/s, angleZ in degrees.
  Usage: put this file as a tab in your sketch, call Wire.begin() yourself.
*/
#include <Wire.h>

enum MPUGyroRange : uint8_t { GYRO_250DPS = 0, GYRO_500DPS = 1, GYRO_1000DPS = 2, GYRO_2000DPS = 3 };
enum MPUAccRange  : uint8_t { ACC_2G = 0, ACC_4G = 1, ACC_8G = 2, ACC_16G = 3 };
enum MPUUpdate    : uint8_t { MPU_ACC = 1, MPU_GYRO = 2, MPU_BOTH = 3 };

class MPU6050Raw {
public:
  MPU6050Raw(TwoWire &w, uint8_t addr = 0x68) : _wire(&w), _addr(addr) {}

  // Returns 0 on success, 1 on I2C error.
  // dlpf: 0..6 -> CONFIG register digital low-pass filter (0 = off, 3 = ~44 Hz).
  uint8_t begin(MPUGyroRange gyroRange = GYRO_2000DPS,
                MPUAccRange accRange = ACC_16G,
                uint8_t dlpf = 0) {
    // Full device reset, then wake with PLL (gyro X) as clock source
    if (!writeReg(REG_PWR_MGMT_1, 0x80)) return 1;
    delay(100);
    if (!writeReg(REG_PWR_MGMT_1, 0x01)) return 1;
    delay(10);

    if (!writeReg(REG_SMPLRT_DIV, 0x00)) return 1;
    if (!writeReg(REG_CONFIG, dlpf & 0x07)) return 1;
    if (!writeReg(REG_GYRO_CONFIG, (gyroRange & 0x03) << 3)) return 1;
    if (!writeReg(REG_ACCEL_CONFIG, (accRange & 0x03) << 3)) return 1;

    static const float gyroLsb[4] = { 131.0f, 65.5f, 32.8f, 16.4f };
    static const float accLsb[4]  = { 16384.0f, 8192.0f, 4096.0f, 2048.0f };
    _gyroLsb = gyroLsb[gyroRange & 0x03];
    _accLsb  = accLsb[accRange & 0x03];

    _angleZ = 0;
    _lastGyroUs = micros();
    return 0;
  }

  // Read sensor data. Values not requested keep their previous reading.
  // Gyro Z is integrated into angleZ on every gyro read (dt = time since last gyro read).
  bool update(MPUUpdate mode = MPU_BOTH) {
    uint8_t b[14];
    if (mode == MPU_BOTH) {
      if (!readRegs(REG_ACCEL_XOUT_H, b, 14)) return false;   // acc(6) temp(2) gyro(6)
      parseAcc(b);
      parseGyro(b + 8);
    } else if (mode == MPU_ACC) {
      if (!readRegs(REG_ACCEL_XOUT_H, b, 6)) return false;
      parseAcc(b);
    } else {
      if (!readRegs(REG_GYRO_XOUT_H, b, 6)) return false;
      parseGyro(b);
    }
    return true;
  }

  void resetAngleZ() {
    _angleZ = 0;
    _lastGyroUs = micros();
  }

  // Keep the board still and flat (Z up). Acc Z offset assumes 1 g.
  // Returns false (offsets unchanged) if an I2C read fails.
  bool calcOffsets(bool doGyro = true, bool doAcc = true, uint16_t samples = 500) {
    if (samples == 0) return false;
    if (samples > 60000) samples = 60000;   // keeps int32 sums from overflowing

    int32_t sAx = 0, sAy = 0, sAz = 0, sGx = 0, sGy = 0, sGz = 0;
    uint8_t b[14];
    for (uint16_t i = 0; i < samples; i++) {
      if (!readRegs(REG_ACCEL_XOUT_H, b, 14)) return false;
      sAx += s16(b, 0);  sAy += s16(b, 2);  sAz += s16(b, 4);
      sGx += s16(b, 8);  sGy += s16(b, 10); sGz += s16(b, 12);
      delay(2);
    }
    float n = (float)samples;
    if (doGyro) {
      _gyroXoff = (sGx / n) / _gyroLsb;
      _gyroYoff = (sGy / n) / _gyroLsb;
      _gyroZoff = (sGz / n) / _gyroLsb;
    }
    if (doAcc) {
      _accXoff = (sAx / n) / _accLsb;
      _accYoff = (sAy / n) / _accLsb;
      _accZoff = (sAz / n) / _accLsb - 1.0f;
    }
    resetAngleZ();
    return true;
  }

  // Getters
  float getAccX()  const { return _accX; }
  float getAccY()  const { return _accY; }
  float getAccZ()  const { return _accZ; }
  float getGyroX() const { return _gyroX; }
  float getGyroY() const { return _gyroY; }
  float getGyroZ() const { return _gyroZ; }
  float getAngleZ() const { return _angleZ; }

  // Offsets (handy for storing a calibration and restoring it at boot)
  void setGyroOffsets(float x, float y, float z) { _gyroXoff = x; _gyroYoff = y; _gyroZoff = z; }
  void setAccOffsets(float x, float y, float z)  { _accXoff = x;  _accYoff = y;  _accZoff = z; }
  float getGyroXoffset() const { return _gyroXoff; }
  float getGyroYoffset() const { return _gyroYoff; }
  float getGyroZoffset() const { return _gyroZoff; }
  float getAccXoffset()  const { return _accXoff; }
  float getAccYoffset()  const { return _accYoff; }
  float getAccZoffset()  const { return _accZoff; }

private:
  // Registers
  static const uint8_t REG_SMPLRT_DIV   = 0x19;
  static const uint8_t REG_CONFIG       = 0x1A;
  static const uint8_t REG_GYRO_CONFIG  = 0x1B;
  static const uint8_t REG_ACCEL_CONFIG = 0x1C;
  static const uint8_t REG_ACCEL_XOUT_H = 0x3B;
  static const uint8_t REG_GYRO_XOUT_H  = 0x43;
  static const uint8_t REG_PWR_MGMT_1   = 0x6B;

  TwoWire *_wire;
  uint8_t _addr;

  float _gyroLsb = 16.4f, _accLsb = 2048.0f;
  float _accX = 0, _accY = 0, _accZ = 0;
  float _gyroX = 0, _gyroY = 0, _gyroZ = 0;
  float _accXoff = 0, _accYoff = 0, _accZoff = 0;
  float _gyroXoff = 0, _gyroYoff = 0, _gyroZoff = 0;
  float _angleZ = 0;
  uint32_t _lastGyroUs = 0;

  static int16_t s16(const uint8_t *b, uint8_t i) {
    return (int16_t)((b[i] << 8) | b[i + 1]);
  }

  void parseAcc(const uint8_t *b) {
    _accX = s16(b, 0) / _accLsb - _accXoff;
    _accY = s16(b, 2) / _accLsb - _accYoff;
    _accZ = s16(b, 4) / _accLsb - _accZoff;
  }

  void parseGyro(const uint8_t *b) {
    uint32_t now = micros();
    float dt = (uint32_t)(now - _lastGyroUs) * 1e-6f;
    _lastGyroUs = now;
    _gyroX = s16(b, 0) / _gyroLsb - _gyroXoff;
    _gyroY = s16(b, 2) / _gyroLsb - _gyroYoff;
    _gyroZ = s16(b, 4) / _gyroLsb - _gyroZoff;
    _angleZ += _gyroZ * dt;
  }

  bool writeReg(uint8_t reg, uint8_t val) {
    _wire->beginTransmission(_addr);
    _wire->write(reg);
    _wire->write(val);
    return _wire->endTransmission() == 0;
  }

  bool readRegs(uint8_t reg, uint8_t *buf, uint8_t len) {
    _wire->beginTransmission(_addr);
    _wire->write(reg);
    if (_wire->endTransmission(true) != 0) return false;   // repeated start
    if (_wire->requestFrom(_addr, len) != len) return false;
    for (uint8_t i = 0; i < len; i++) buf[i] = _wire->read();
    return true;
  }
};