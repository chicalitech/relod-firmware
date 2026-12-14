#include "sensors.h"

#include <cmath>

namespace sensors {

bool readRegs(uint8_t addr, uint8_t reg, uint8_t* data, size_t len) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;  // repeated start
  if (Wire.requestFrom(addr, len) != len) return false;
  for (size_t i = 0; i < len; ++i) data[i] = Wire.read();
  return true;
}

bool writeReg(uint8_t addr, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool updateReg(uint8_t addr, uint8_t reg, uint8_t mask, uint8_t value) {
  uint8_t current = 0;
  if (!readRegs(addr, reg, &current, 1)) return false;
  return writeReg(addr, reg, static_cast<uint8_t>((current & ~mask) | (value & mask)));
}

// --- BMA400 (datasheet BST-BMA400-DS000) ---
namespace bma {
constexpr uint8_t kChipId = 0x00, kStatus = 0x03, kAccData = 0x04, kIntStat0 = 0x0E;
constexpr uint8_t kAccConfig0 = 0x19, kAccConfig1 = 0x1A, kInt1Map = 0x21, kIntIoCtrl = 0x24;
constexpr uint8_t kAutoWakeup1 = 0x2D, kWakeupIntConfig0 = 0x2F, kCommand = 0x7E;
constexpr uint8_t kExpectedChipId = 0x90, kSoftReset = 0xB6;
constexpr uint8_t kRange2g = 0x00, kOdr100Hz = 0x08;
}  // namespace bma

bool Bma400::begin() {
  writeReg(kAddress, bma::kCommand, bma::kSoftReset);  // may NACK while resetting
  delay(5);  // power-up time after reset, as the Bosch API waited
  uint8_t id = 0;
  if (!readRegs(kAddress, bma::kChipId, &id, 1) || id != bma::kExpectedChipId) return false;
  // ACC_CONFIG1: range in bits 7:6, ODR in bits 3:0 (oversampling bits kept).
  return updateReg(kAddress, bma::kAccConfig1, 0xCF,
                   static_cast<uint8_t>((bma::kRange2g << 6) | bma::kOdr100Hz)) &&
         setMode(Normal);
}

// The mode switch completes within one sample period; callers wait as needed.
bool Bma400::setMode(Mode mode) {
  return updateReg(kAddress, bma::kAccConfig0, 0x03, mode);
}

bool Bma400::getMode(Mode& mode) {
  uint8_t status = 0;
  if (!readRegs(kAddress, bma::kStatus, &status, 1)) return false;
  mode = static_cast<Mode>((status >> 1) & 0x03);
  return true;
}

bool Bma400::read(Acceleration& out) {
  uint8_t raw[6];
  if (!readRegs(kAddress, bma::kAccData, raw, sizeof(raw))) return false;
  auto axis = [&](int i) {
    int value = (raw[i + 1] & 0x0F) << 8 | raw[i];
    if (value > 2047) value -= 4096;  // 12-bit two's complement
    return value * (2.0f / 2048.0f);  // +/-2 g full scale
  };
  out = {axis(0), axis(2), axis(4)};
  return true;
}

bool Bma400::clearInterrupts() {
  uint8_t status[3];
  return readRegs(kAddress, bma::kIntStat0, status, sizeof(status));
}

bool Bma400::armWakeup(uint8_t threshold) {
  // WKUP_INT_CONFIG0..4: one-time reference update, 2 samples, X/Y/Z enabled,
  // the threshold, and zero manual references (the one-time update sets them).
  const uint8_t config[5] = {static_cast<uint8_t>(0x01 | (0x01 << 2) | (0x07 << 5)), threshold, 0, 0, 0};
  for (uint8_t i = 0; i < sizeof(config); ++i) {
    if (!writeReg(kAddress, bma::kWakeupIntConfig0 + i, config[i])) return false;
  }
  return updateReg(kAddress, bma::kInt1Map, 0x01, 0x01) &&           // wakeup -> INT1
         updateReg(kAddress, bma::kIntIoCtrl, 0x06, 0x01 << 1) &&    // INT1 push-pull, active high
         clearInterrupts() &&
         updateReg(kAddress, bma::kAutoWakeup1, 0x02, 0x02);         // wake-up interrupt on
}

// --- Si7021 (datasheet Si7021-A20 rev 1.2) ---
namespace si {
constexpr uint8_t kMeasureRhNoHold = 0xF5, kTempFromRh = 0xE0, kReadUser1 = 0xE7, kReset = 0xFE;
constexpr uint8_t kDefaultUser1 = 0x3A;
constexpr uint32_t kConversionTimeoutMs = 100;

// CRC-8, polynomial x^8 + x^5 + x^4 + 1 (0x31), initial value 0.
uint8_t crc8(const uint8_t* data, size_t len) {
  uint8_t crc = 0;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) crc = (crc & 0x80) ? (crc << 1) ^ 0x31 : crc << 1;
  }
  return crc;
}

bool command(uint8_t addr, uint8_t cmd) {
  Wire.beginTransmission(addr);
  Wire.write(cmd);
  return Wire.endTransmission() == 0;
}
}  // namespace si

bool Si7021::readUserRegister(uint8_t& value) {
  return readRegs(kAddress, si::kReadUser1, &value, 1);
}

bool Si7021::begin() {
  uint8_t user = 0;
  if (readUserRegister(user) && user == si::kDefaultUser1) return true;
  // Unexpected settings or no answer: reset once (15 ms max) and check again.
  if (!si::command(kAddress, si::kReset)) return false;
  delay(50);
  return readUserRegister(user) && user == si::kDefaultUser1;
}

bool Si7021::read(float& temperatureC, float& humidity) {
  temperatureC = NAN;
  humidity = NAN;
  if (!si::command(kAddress, si::kMeasureRhNoHold)) return false;
  delay(20);  // RH (12 ms) + temperature (10.8 ms) conversion, worst case ~23 ms
  uint8_t raw[3];
  bool ready = false;
  const uint32_t started = millis();
  do {
    // The sensor NACKs reads until the conversion is done.
    if (Wire.requestFrom(kAddress, static_cast<size_t>(3)) == 3) {
      for (uint8_t& b : raw) b = Wire.read();
      ready = true;
      break;
    }
    delay(6);
  } while (millis() - started < si::kConversionTimeoutMs);
  if (!ready || si::crc8(raw, 2) != raw[2]) return false;
  const float rh = ((raw[0] << 8 | raw[1]) * 125.0f / 65536.0f) - 6.0f;
  humidity = rh > 100.0f ? 100.0f : rh;
  uint8_t temp[2];
  if (!readRegs(kAddress, si::kTempFromRh, temp, sizeof(temp))) return true;  // humidity only
  temperatureC = ((temp[0] << 8 | temp[1]) * 175.72f / 65536.0f) - 46.85f;
  return true;
}

// --- MAX17048 (datasheet MAX17048/MAX17049 rev 7) ---
namespace max {
constexpr uint8_t kVcell = 0x02, kSoc = 0x04, kVersion = 0x08, kConfig = 0x0C;
}

bool Max17048::read16(uint8_t reg, uint16_t& value) {
  uint8_t raw[2];
  for (int attempt = 0; attempt < 3; ++attempt) {
    if (readRegs(kAddress, reg, raw, sizeof(raw))) {
      value = raw[0] << 8 | raw[1];
      return true;
    }
    delay(50);
  }
  return false;
}

bool Max17048::begin() {
  uint16_t version = 0;
  return read16(max::kVersion, version) && (version & 0x0010);  // MAX17048/9 report 0x001x
}

float Max17048::voltage() {
  uint16_t raw = 0;
  return read16(max::kVcell, raw) ? raw * 78.125e-6f : NAN;  // 78.125 uV per LSB
}

float Max17048::soc() {
  uint16_t raw = 0;
  return read16(max::kSoc, raw) ? raw / 256.0f : NAN;  // 1/256 % per LSB
}

bool Max17048::setAlertThreshold(uint8_t percent) {
  uint16_t config = 0;
  if (!read16(max::kConfig, config)) return false;
  // ATHD (bits 4:0) holds 32 - percent, for 1..32 %.
  config = (config & 0xFFE0) | (32 - constrain(percent, 1, 32));
  Wire.beginTransmission(kAddress);
  Wire.write(max::kConfig);
  Wire.write(config >> 8);
  Wire.write(config & 0xFF);
  return Wire.endTransmission() == 0;
}

}  // namespace sensors
