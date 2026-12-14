// Small I2C drivers for the lid's BMA400, Si7021 and MAX17048.
//
// They replace the SparkFun/Adafruit libraries with only the registers this
// firmware uses. Register writes match what those libraries sent, minus waits
// and reads the firmware never needed (see README "Sensor drivers").
#pragma once

#include <Arduino.h>
#include <Wire.h>

namespace sensors {

// Register access shared by the drivers. Every call reports I2C failure, and
// short reads count as failure (the old libraries kept stale buffer bytes).
bool readRegs(uint8_t addr, uint8_t reg, uint8_t* data, size_t len);
bool writeReg(uint8_t addr, uint8_t reg, uint8_t value);
bool updateReg(uint8_t addr, uint8_t reg, uint8_t mask, uint8_t value);

struct Acceleration { float x, y, z; };

// Bosch BMA400 accelerometer at 0x14, used at +/-2 g and 100 Hz.
class Bma400 {
 public:
  enum Mode : uint8_t { Sleep = 0, LowPower = 1, Normal = 2 };
  // Soft reset, check the chip ID, then set +/-2 g, 100 Hz and normal mode.
  bool begin();
  bool setMode(Mode mode);
  bool getMode(Mode& mode);
  bool read(Acceleration& out);
  // Auto-wakeup on any-axis motion (threshold in 8 mg steps, reference taken
  // once, 2 samples), routed to INT1 as a push-pull active-high pin.
  bool armWakeup(uint8_t threshold);
  // Reading INT_STAT0..2 clears latched interrupt status.
  bool clearInterrupts();

 private:
  static constexpr uint8_t kAddress = 0x14;
};

// Silicon Labs Si7021 humidity/temperature sensor at 0x40.
class Si7021 {
 public:
  // Checks the sensor answers with its default user register; resets it once if not.
  bool begin();
  // One humidity conversion; the temperature comes from that same conversion
  // (command 0xE0), so no second 20 ms measurement is needed. NAN on failure.
  bool read(float& temperatureC, float& humidity);

 private:
  static constexpr uint8_t kAddress = 0x40;
  bool readUserRegister(uint8_t& value);
};

// Maxim MAX17048 fuel gauge at 0x36.
class Max17048 {
 public:
  bool begin();
  float voltage();   // V, NAN on failure
  float soc();       // %, NAN on failure
  bool setAlertThreshold(uint8_t percent);

 private:
  static constexpr uint8_t kAddress = 0x36;
  bool read16(uint8_t reg, uint16_t& value);
};

}  // namespace sensors
