// Relod SparkFun firmware: qualify lid orientation before ranging, report briefly, then sleep.
//
// Wake-cycle overview (setup() is the main workflow; loop() is normally unused):
//   Charger change -> update battery/display -> resume the existing sleep deadline.
//   Lid motion / timer / reset -> qualify lid -> measure if stable -> report -> sleep.
//   A reset also permits Wi-Fi setup; ordinary sleep wakes never open the portal.
//
// power_policy.h holds the lid qualification, charger thresholds, retry timing,
// and queue rules. platformio.ini holds board selection and lid calibration.
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiManager.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <ArduinoJson.h>
#include <Wire.h>
#include <SPI.h>
#include <SparkFun_VL53L5CX_Library.h>
#include <SparkFun_BMA400_Arduino_Library.h>
#include <SparkFun_MAX1704x_Fuel_Gauge_Arduino_Library.h>
#include <Adafruit_Si7021.h>
#include <Adafruit_ThinkInk.h>
#include <Fonts/FreeSans9pt7b.h>
#include <Fonts/FreeSansBold9pt7b.h>
#include <Preferences.h>
#include <Update.h>
#include <esp_mac.h>
#include <esp_rtc_time.h>
#include <esp_sleep.h>
#include <driver/rtc_io.h>
#include <esp_sntp.h>
#include <mbedtls/sha256.h>
#include <time.h>
#include <type_traits>
#include "display_preferences.h"
#include "display_regions.h"
#include "health.h"
#include "power_policy.h"
#include "release_identity.h"
#include "ota_policy.h"
#include "traca_upload.h"

extern const char otaRoots[] asm("_binary_certs_ota_roots_pem_start");

// --- Configuration: firmware identity, timing limits, and GPIO wiring ---
constexpr char kVersion[] = RELOD_FIRMWARE_VERSION;
constexpr char kMeasurementUrl[] = "https://relod.fly.dev/measurement";
constexpr char kMetadataUrl[] = "https://relod.fly.dev/latest_firmware";
constexpr char kDisplaySettingsUrl[] = "https://relod.fly.dev/device/display-settings/check-in";
constexpr char kDisplayPreferencesNamespace[] = "display-prefs";
#ifdef RELOD_TRACA_HOST
// TRACA builds upload to the TRACA Worker instead of relod.fly.dev. The device
// credential is provisioned over USB into NVS; it is never compiled in.
constexpr char kTracaObservationsUrl[] = "https://" RELOD_TRACA_HOST "/api/device/observations";
constexpr char kTracaNamespace[] = "traca";
constexpr uint32_t kTracaProvisionWindowMs = 8000;
extern const char tracaRoots[] asm("_binary_certs_traca_roots_pem_start");
#endif
constexpr uint32_t kDisplaySettingsBudgetMs = 9000;
constexpr size_t kDisplaySettingsMaxBytes = 768;
constexpr char kTimeZone[] = "PST8PDT,M3.2.0,M11.1.0";
constexpr uint64_t kDayMs = 24ULL * 60 * 60 * 1000;
constexpr uint32_t kNetworkBudgetMs = 30000;
constexpr uint32_t kGateWaitMs = 2000;
constexpr uint32_t kRtcMagic = 0x524C0809;
constexpr uint8_t kMinValidZones = 8;
constexpr int kMotionPin = 3;
constexpr int kChargerYellowPin = 2;
constexpr int kChargerGreenPin = 1;
constexpr uint64_t kChargerMask = (1ULL << kChargerYellowPin) | (1ULL << kChargerGreenPin);
#ifndef EPD_BUSY_PIN
#define EPD_BUSY_PIN 18
#endif
#ifndef LID_CLOSED_X
#define LID_CLOSED_X 0.0f
#endif
#ifndef LID_CLOSED_Y
#define LID_CLOSED_Y 0.0f
#endif
#ifndef LID_CLOSED_Z
#define LID_CLOSED_Z 1.0f
#endif
#ifndef RELOD_DEBUG
#define RELOD_DEBUG 0
#endif
// Calibrate this direction with the accelerometer physically mounted on the
// closed lid. platformio.ini supplies the measured reference for this assembly.
constexpr relod::LidConfig kLidConfig{
    {LID_CLOSED_X, LID_CLOSED_Y, LID_CLOSED_Z}, 12.0f, 0.035f, 750};

// --- Display driver: keep a disconnected or stuck panel from blocking sleep ---
// The installed driver has an unbounded BUSY loop. Bound it without patching
// a downloaded library; later waits in this wake return immediately on fault.
#if RELOD_EPD_JD79661
using DisplayPanel = ThinkInk_213_Quadcolor_AJHE5;
constexpr int kDisplayBusyLevel = LOW;
// The quad-color panel's nominal refresh delay is 13 s, but RELOD-6514 measured
// 22 s to 40 s on one evening (slower when cold). Allow 60 s so a slow but
// working refresh is not treated as a stuck panel.
constexpr uint32_t kDisplayBusyTimeoutMs = 60000;
#else
using DisplayPanel = ThinkInk_213_Grayscale4_MFGN;
constexpr int kDisplayBusyLevel = HIGH;
constexpr uint32_t kDisplayBusyTimeoutMs = 12000;
#endif
// Previous wake's display timing, printed on the next wake: USB serial does not
// survive light sleep, so the wake that measured it often cannot print it.
RTC_DATA_ATTR uint32_t lastRefreshMs = 0, lastLightSleepMs = 0;
RTC_DATA_ATTR char lastRefreshWhy[48] = "";
char refreshWhy[48] = "none"; // This wake's last refresh: kind and changed regions.
uint32_t lightSleepMs = 0; // This wake's time in BUSY light sleep.

// Lid watch: after the lid check, the BMA400 motion interrupt stays armed for the
// rest of the wake, so an opening during Wi-Fi or the ~40 s e-ink refresh is still
// recorded. Defined with the lid code below.
constexpr uint32_t kLidWatchSliceMs = 2000;   // Longest light-sleep slice while watching.
constexpr uint32_t kLidWatchSampleMs = 5000;  // Longest lid sampling after motion fires.
bool lidWatchArmed = false;
// This wake's lid-watch activity, printed on the next wake with the timing line.
struct LidWatchStats { uint8_t motions, openings, closes; };
LidWatchStats lidWatchStats{};
RTC_DATA_ATTR LidWatchStats lastLidWatchStats{};
bool gpioWakeEnabled = false;
bool lidMotionDuringWake = false, lidOpenedDuringWake = false;
void serviceLidWatch();

class BatteryDisplay : public DisplayPanel {
 public:
#if RELOD_EPD_JD79661
  BatteryDisplay() : DisplayPanel(17, 16, 5, -1, EPD_BUSY_PIN, &SPI) {}
#else
  BatteryDisplay() : DisplayPanel(17, 16, 5, -1, EPD_BUSY_PIN, &SPI, 0) {}
#endif
  void begin() {
#if RELOD_EPD_JD79661
    DisplayPanel::begin(THINKINK_QUADCOLOR);
    setRotation(1); // JD79661 native dimensions are 122 x 250.
#else
    DisplayPanel::begin(THINKINK_MONO);
    setRotation(2); // MFGN native dimensions are 250 x 122.
#endif
  }
  bool timedOut = false;
  bool refreshBusySeen = false;
  uint32_t refreshMs = 0;
#if RELOD_EPD_JD79661
  // Refresh only a full-width band of the screen from the already-drawn buffer, using
  // the controller's partial window (PTL, 0x83). It takes as long as a full refresh,
  // but the rest of the screen stays still. powerUp() hardware-resets the controller,
  // so the next full refresh starts with the partial window off again.
  void displayBand(relod::ScreenBand band) {
    const auto window = relod::nativeWindow(band);
    powerUp();
    const uint8_t ptl[] = {
        uint8_t(window.x0 >> 8), uint8_t(window.x0), uint8_t(window.x1 >> 8), uint8_t(window.x1),
        uint8_t(window.y0 >> 8), uint8_t(window.y0), uint8_t(window.y1 >> 8), uint8_t(window.y1),
        0x01};  // PMODE = 1: partial window on
    EPD_command(0x83, ptl, sizeof ptl);
    EPD_command(0x10, false);  // Data start: window contents only.
    dcHigh();
    constexpr int16_t kRowBytes = 32;  // 128 native sources, 2 bits per pixel.
    for (int16_t y = window.y0; y <= window.y1; ++y) {
      for (int16_t b = window.x0 >> 2; b <= (window.x1 >> 2); ++b) {
        SPItransfer(buffer1[b + y * kRowBytes]);
      }
    }
    csHigh();
    update();
    powerDown();
  }
#endif
 protected:
  void update() override {
    refreshBusySeen = false;
    refreshing = true;
    const uint32_t started = millis();
    DisplayPanel::update();
    refreshMs = millis() - started;
    refreshing = false;
  }

  void busy_wait() override {
    if (timedOut) return;
    const uint32_t started = millis();
    while (digitalRead(EPD_BUSY_PIN) == kDisplayBusyLevel) {
      if (refreshing) refreshBusySeen = true;
      // Lid motion while the panel refreshes: record it, then keep waiting.
      serviceLidWatch();
      const uint32_t elapsed = millis() - started;
      if (elapsed >= kDisplayBusyTimeoutMs) { timedOut = true; break; }
      // Sleep in short slices so a motion pulse missed by the GPIO wake is still
      // caught by the next check (the BMA400 stays in normal mode after it fires).
      const uint32_t remaining = kDisplayBusyTimeoutMs - elapsed;
      const uint32_t slice = lidWatchArmed ? min(remaining, kLidWatchSliceMs) : remaining;
      if (!sleepUntilNotBusy(slice)) delay(10);
    }
  }

 private:
  // The panel runs its own waveform for 22-40 s; the CPU only waits for BUSY to
  // clear. Light sleep (GPIO + timer wake) keeps pins and RAM, so the wait costs
  // a fraction of the awake current. The lid motion pin is a second wake source,
  // so an opening during the refresh is still seen. Skipped with the radio on
  // (setup portal) and in debug builds, where USB serial must stay attached.
  static bool sleepUntilNotBusy(uint32_t maxMs) {
#if RELOD_DEBUG
    (void)maxMs;
    return false;
#else
    if (WiFi.getMode() != WIFI_OFF) return false;
    const auto pin = static_cast<gpio_num_t>(EPD_BUSY_PIN);
    const auto motion = static_cast<gpio_num_t>(kMotionPin);
    const auto ready = kDisplayBusyLevel == LOW ? GPIO_INTR_HIGH_LEVEL : GPIO_INTR_LOW_LEVEL;
    if (gpio_wakeup_enable(pin, ready) != ESP_OK) return false;
    // A line already high would wake at once: busy_wait services it first.
    if (lidWatchArmed && digitalRead(kMotionPin) == LOW) gpio_wakeup_enable(motion, GPIO_INTR_HIGH_LEVEL);
    const uint32_t before = millis();
    gpioWakeEnabled = esp_sleep_enable_gpio_wakeup() == ESP_OK;
    bool slept = gpioWakeEnabled &&
        esp_sleep_enable_timer_wakeup(uint64_t(maxMs) * 1000ULL) == ESP_OK &&
        esp_light_sleep_start() == ESP_OK;
    if (slept) lightSleepMs += millis() - before;
    disableGpioWake();
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_TIMER);
    return slept;
#endif
  }

 public:
  // Light-sleep GPIO wake must never carry into deep sleep (it showed up as a
  // stray wake cause 7 right after sleep). Safe to call when nothing is armed.
  static void disableGpioWake() {
    gpio_wakeup_disable(static_cast<gpio_num_t>(EPD_BUSY_PIN));
    gpio_wakeup_disable(static_cast<gpio_num_t>(kMotionPin));
    // Disabling a source that is not enabled logs an IDF error, so track it.
    if (gpioWakeEnabled) esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_GPIO);
    gpioWakeEnabled = false;
  }

 private:
  bool refreshing = false;
};

// --- State: queued measurements and data retained through deep sleep ---
// Each Sample is a snapshot; retrying a POST must not replace its original values.
struct Sample {
  uint64_t capturedMs;
  uint32_t sequence;
  float temperature, humidity, voltage, soc;
  float red, yellow, green;
  relod::Vector3 acceleration;
  int16_t distance[64];
  uint8_t validZones;
  int64_t measuredUnix; // Wall-clock capture time, frozen once known; 0 = unknown.
};
// RTC memory survives deep sleep, but is reset on cold boot or layout changes.
// Increment kRtcMagic whenever this layout changes to reject incompatible data.
struct Retained {
  uint32_t magic, session, sequence;
  uint64_t reportDueMs, otaDueMs, timeSyncDueMs, nextMotionMs;
  uint64_t lastOpenedMs;
  uint32_t skipped;
  uint64_t displayRetryMs;
  int lastHttpStatus;
  uint32_t lastPostMs, lastAwakeMs;
  uint8_t lidRetries;
  bool pendingLid, haveLastGood, haveOpened;
  Sample lastGood;
  relod::ClimateCache climate;
  relod::LidEvents lidEvents;
  uint64_t scheduledWakeMs, chargerWakeWindowMs;
  uint8_t chargerWakeCount, chargerRetryCount;
  bool resumeMotion, chargerRetryWake;
  relod::ChargerState displayedCharger;
  char displayState[32], displaySsid[33];
  bool displayConnected, displayWifiAttempted;
  relod::Queue<Sample, 4> pending;
  relod::HealthSnapshot health;
  relod::DisplayPreferences displayPreferences;
  uint32_t displayedPreferencesRevision;
  uint32_t displayTimeouts; // BUSY timeouts since the last cold boot, for the server.
  // Per-region content hashes of what the panel shows, for region updates.
  uint32_t displayFrameHash, displayHeaderHash, displayTempHash, displayInfoHash;
  uint8_t displayPartialCount; // Window refreshes since the last full refresh.
  uint8_t displayFailures, motionArmFailures; // Consecutive failures, for backoff.
};
static_assert(sizeof(Retained) < 3000, "Keep the RTC queue small");
static_assert(std::is_trivial<Retained>::value, "RTC state must not reinitialize on wake");
RTC_DATA_ATTR Retained retained{};
// True only while the distance sensor holds its firmware in sleep mode. Deep
// sleep keeps the sensor powered, so the next wake can resume it instead of
// re-uploading ~86 KB over I2C. Any reset or power loss reinitializes it to false.
RTC_DATA_ATTR bool tofFirmwareResident = false;

// --- Per-wake objects and scratch data (recreated after every deep-sleep wake) ---
SparkFun_VL53L5CX imager;
VL53L5CX_ResultsData ranging;
BMA400 accelerometer;
SFE_MAX1704X battery(MAX1704X_MAX17048);
Adafruit_Si7021 climate;
BatteryDisplay display;
bool accelerometerPresent = false;
bool accelerometerReady = false, imagerAttempted = false, imagerRunning = false;
bool imagerLoaded = false; // Sensor firmware is known to be running this wake.
bool batteryReady = false, displayReady = false;
bool coldBoot = true;
bool connectedForDisplay = false;
bool wifiAttemptedForDisplay = false;
int rssiForDisplay = -127;
String ssidForDisplay = "Not connected";
String deviceId;
relod::Vector3 acceleration{NAN, NAN, NAN};
float batterySoc = NAN, batteryVoltage = NAN;
struct ChargerReading {
  uint32_t yellowMv = 0, greenMv = 0;
  relod::ChargerState state = relod::ChargerState::Unknown;
} charger;
float currentTemperature = NAN, currentHumidity = NAN;
uint32_t wifiConnectMs = 0;
volatile bool timeSynced = false;

using relod::Health;
using relod::Subsystem;
relod::HealthSnapshot wakeHealth{};

void logHealth() {
  const bool changed = retained.health.merge(wakeHealth);
  if (!coldBoot && !changed && !RELOD_DEBUG) return;
  Serial.print("Health:");
  for (size_t i = 0; i < relod::kSubsystemCount; ++i) {
    Serial.printf(" %s=%s", relod::kSubsystemNames[i], relod::healthText(retained.health.values[i]));
  }
  Serial.println();
}

// Scheduling uses the RTC counter across sleep; human-readable dates use wall time.
uint64_t monotonicMs() { return esp_rtc_get_time_us() / 1000; }
bool validTime() { return time(nullptr) >= 1704067200; }

// --- Lid qualification: remember openings, then require level and still before ranging ---
bool readAcceleration() {
  if (!accelerometerReady) return false;
  if (accelerometer.getSensorData() != BMA400_OK) {
    wakeHealth.set(Subsystem::Lid, Health::ReadFailed);
    return false;
  }
  wakeHealth.set(Subsystem::Lid, Health::Ok);
  acceleration = {accelerometer.data.accelX, accelerometer.data.accelY, accelerometer.data.accelZ};
  const float magnitude = std::sqrt(acceleration.x * acceleration.x +
      acceleration.y * acceleration.y + acceleration.z * acceleration.z);
  const bool validGravity = std::isfinite(magnitude) && magnitude >= 0.90f && magnitude <= 1.10f;
  if (retained.lidEvents.observe(validGravity, !relod::horizontal(acceleration, kLidConfig))) {
    retained.lastOpenedMs = monotonicMs();
    retained.haveOpened = true;
    Serial.println("Lid opening detected: closed-to-tilted transition.");
  }
  return true;
}

bool waitForStableLid(relod::LidGate& gate) {
  gate.reset();
  const uint32_t started = millis();
  do {
    const bool ok = readAcceleration();
    if (gate.observe(acceleration, millis(), ok)) {
      retained.lidEvents.confirmClosed();
      return true;
    }
    delay(50); // BMA400 runs at 100 Hz while qualifying the lid.
  } while (millis() - started < kGateWaitMs);
  return false;
}

void initAccelerometer() {
  for (int attempt = 0; attempt < 2 && !accelerometerReady; ++attempt) {
    accelerometerReady = accelerometer.beginI2C(BMA400_I2C_ADDRESS_DEFAULT) == BMA400_OK;
    if (!accelerometerReady) delay(50);
  }
  accelerometerPresent = accelerometerReady;
  if (accelerometerReady) {
    accelerometerReady = accelerometer.setRange(BMA400_RANGE_2G) == BMA400_OK &&
                         accelerometer.setODR(BMA400_ODR_100HZ) == BMA400_OK &&
                         accelerometer.setMode(BMA400_MODE_NORMAL) == BMA400_OK;
    delay(30);
  }
  if (!accelerometerReady) {
    wakeHealth.set(Subsystem::Lid, accelerometerPresent ? Health::ConfigFailed : Health::InitFailed);
  }
}

// --- Distance sensor: wake only for qualified measurements, then explicitly sleep ---
// Every range attempt, including partial initialization failures, is cleaned up
// before any network activity. ESP32 deep sleep does not turn off sensor rails.
void sleepImager() {
  if (!imagerAttempted) return;
  const bool stopped = !imagerRunning || imager.stopRanging();
  const bool slept = imager.setPowerMode(SF_VL53L5CX_POWER_MODE::SLEEP);
  wakeHealth.set(Subsystem::TofPower, !slept ? Health::SleepFailed :
      (stopped ? Health::Ok : Health::StopFailed));
  if (!slept) {
    Serial.println("Warning: distance sensor did not acknowledge sleep; inspect sleep current.");
  }
  tofFirmwareResident = imagerLoaded && slept;
  imagerRunning = false;
  imagerAttempted = false;
  imagerLoaded = false;
}

constexpr uint8_t kImagerResolution = 64;
constexpr uint8_t kImagerFrequencyHz = 15;

void releaseImagerObjects() {
  delete imager.Dev;
  delete imager.VL53L5CX_i2c;
  imager.Dev = nullptr;
  imager.VL53L5CX_i2c = nullptr;
}

// Full start: SparkFun begin() reboots the sensor and uploads its firmware.
bool beginImager() {
  releaseImagerObjects(); // begin() allocates fresh objects on every call.
  imagerLoaded = imager.begin(0x29, Wire);
  return imagerLoaded;
}

// The vendored ULD wake poll never times out. Only wake a sensor that still
// reports our sleep command (register 0x09 == 0x02), and bound the wait.
bool wakeSleepingImager() {
  VL53L5CX_Platform* platform = &imager.Dev->platform;
  uint8_t value = 0;
  bool awake = false;
  if (WrByte(platform, 0x7FFF, 0x00) == 0 && RdByte(platform, 0x0009, &value) == 0 &&
      value == 0x02 && WrByte(platform, 0x0009, 0x04) == 0) {
    for (int attempt = 0; attempt < 50 && !awake; ++attempt) {
      awake = RdByte(platform, 0x0006, &value) == 0 && (value & 0x01);
      if (!awake) delay(10);
    }
  }
  WrByte(platform, 0x7FFF, 0x02);
  return awake;
}

// Warm start: the sensor slept with firmware and configuration retained, so wake
// it and confirm the configuration instead of rebooting it. Any mismatch or I2C
// error returns false and the caller falls back to the full start.
bool resumeImager() {
  if (!tofFirmwareResident) return false;
  tofFirmwareResident = false; // Re-armed only by a successful sleepImager().
  releaseImagerObjects();
  imager.VL53L5CX_i2c = new SparkFun_VL53L5CX_IO();
  imager.Dev = new VL53L5CX_Configuration();
  imager.Dev->platform.VL53L5CX_i2c = imager.VL53L5CX_i2c;
  if (!imager.VL53L5CX_i2c->begin(0x29, Wire)) return false;
  if (!wakeSleepingImager()) return false;
  uint8_t resolution = 0, frequency = 0;
  if (vl53l5cx_get_resolution(imager.Dev, &resolution) != 0 || resolution != kImagerResolution) return false;
  if (vl53l5cx_get_ranging_frequency_hz(imager.Dev, &frequency) != 0 || frequency != kImagerFrequencyHz) return false;
  imagerLoaded = true;
  return true;
}

Health configureImager() {
  imagerAttempted = true;
  const uint32_t started = millis();
  if (resumeImager()) {
    Serial.printf("Distance sensor resumed in %lu ms.\n", static_cast<unsigned long>(millis() - started));
    return Health::Ok;
  }
  if (!beginImager()) return Health::InitFailed;
  if (!imager.setPowerMode(SF_VL53L5CX_POWER_MODE::WAKEUP)) return Health::WakeFailed;
  if (!imager.setResolution(kImagerResolution) || !imager.setRangingFrequency(kImagerFrequencyHz)) {
    return Health::ConfigFailed;
  }
  Serial.printf("Distance sensor started in %lu ms.\n", static_cast<unsigned long>(millis() - started));
  return Health::Ok;
}

bool takeDistanceSample(Sample& sample) {
  Health outcome = configureImager();
  // Initialization uploads sensor firmware and takes time. Qualify the lid
  // again afterward, then continue checking while awaiting and reading a frame.
  relod::LidGate gate(kLidConfig);
  if (outcome == Health::Ok) {
    if (!waitForStableLid(gate)) {
      outcome = Health::LidUnstable;
    } else {
      imagerRunning = imager.startRanging();
      outcome = imagerRunning ? Health::FrameTimeout : Health::StartFailed;
    }
  }
  const uint32_t started = millis();
  while (imagerRunning && millis() - started < 1000) {
    const bool readOk = readAcceleration();
    if (!gate.observe(acceleration, millis(), readOk)) {
      outcome = Health::LidUnstable;
      break;
    }
    if (imager.isDataReady()) {
      if (!imager.getRangingData(&ranging)) {
        outcome = Health::ReadFailed;
        delay(50);
        continue;
      }
      const bool finalReadOk = readAcceleration();
      if (!gate.observe(acceleration, millis(), finalReadOk)) {
        outcome = Health::LidUnstable;
        break;
      }
      sample.validZones = 0;
      for (int y = 0, output = 0; y < 64; y += 8) {
        for (int x = 7; x >= 0; --x, ++output) {
          const int i = x + y;
          const bool usable = (ranging.target_status[i] == 5 || ranging.target_status[i] == 9) &&
                              ranging.nb_target_detected[i] > 0 &&
                              ranging.distance_mm[i] > 0 && ranging.distance_mm[i] < 3500;
          sample.distance[output] = usable ? ranging.distance_mm[i] : 0;
          sample.validZones += usable;
        }
      }
      outcome = sample.validZones >= kMinValidZones ? Health::Ok : Health::TooFewZones;
      sample.acceleration = acceleration;
      break;
    }
    delay(50);
  }
  wakeHealth.set(Subsystem::Tof, outcome);
  sleepImager();
  if (RELOD_DEBUG) Serial.printf("ToF attempt: %s, valid zones=%u\n",
      relod::healthText(outcome), static_cast<unsigned>(sample.validZones));
  return outcome == Health::Ok;
}

// --- Charger, battery, and climate readings ---
const char* chargerStateText(relod::ChargerState state) {
  switch (state) {
    case relod::ChargerState::Unplugged: return "unplugged";
    case relod::ChargerState::Charging: return "charging";
    case relod::ChargerState::Full: return "full";
    default: return "unknown";
  }
}

// Classify the yellow/green pair rather than treating every low voltage as charging.
// Average ADC noise, then require three matching states before trusting a transition.
void readCharger() {
  auto previous = relod::ChargerState::Unknown;
  uint8_t matching = 0;
  for (uint8_t sample = 0; sample < 8; ++sample) {
    uint32_t yellow = 0, green = 0;
    for (uint8_t average = 0; average < 4; ++average) {
      yellow += analogReadMilliVolts(kChargerYellowPin);
      green += analogReadMilliVolts(kChargerGreenPin);
    }
    charger.yellowMv = yellow / 4;
    charger.greenMv = green / 4;
    const auto state = relod::chargerState(charger.yellowMv, charger.greenMv);
    matching = state == previous ? matching + 1 : 1;
    previous = state;
    if (matching >= 3) { charger.state = state; return; }
    delay(50);
  }
  charger.state = relod::ChargerState::Unknown;
}

void readBattery() {
  batteryReady = battery.begin();
  if (!batteryReady) {
    wakeHealth.set(Subsystem::Gauge, Health::InitFailed);
    return;
  }
  // Preserve the fuel gauge's ongoing estimate across ESP32 sleep cycles.
  batteryVoltage = battery.getVoltage();
  batterySoc = battery.getSOC();
  const bool valid = std::isfinite(batteryVoltage) && batteryVoltage > 0 &&
      std::isfinite(batterySoc) && batterySoc >= 0 && batterySoc <= 100;
  wakeHealth.set(Subsystem::Gauge, valid ? Health::Ok : Health::InvalidRead);
  if (coldBoot) battery.setThreshold(20);
}

void readClimate() {
  // One bounded sensor attempt per ordinary wake, even with a tilted lid.
  // The setup portal uses this same reading; no background polling is added.
  if (!climate.begin()) {
    wakeHealth.set(Subsystem::Climate, Health::InitFailed);
    return;
  }
  const float temperature = climate.readTemperature();
  const float humidity = climate.readHumidity();
  const bool valid = retained.climate.update(temperature, humidity, monotonicMs());
  wakeHealth.set(Subsystem::Climate, valid ? Health::Ok : Health::InvalidRead);
  if (valid) {
    currentTemperature = temperature;
    currentHumidity = humidity;
  } else if (RELOD_DEBUG && retained.climate.valid) {
    Serial.printf("Climate cache age=%lu s\n",
        static_cast<unsigned long>((monotonicMs() - retained.climate.capturedMs) / 1000));
  }
}

// Freeze telemetry and assign a sequence number before the sample enters the queue.
void finishSample(Sample& sample) {
  sample.capturedMs = monotonicMs();
  sample.sequence = ++retained.sequence;
  sample.measuredUnix = validTime() ? static_cast<int64_t>(time(nullptr)) : 0;
  // Never attach an old cached climate pair to a new POST.
  sample.temperature = currentTemperature;
  sample.humidity = currentHumidity;
  sample.voltage = batteryVoltage;
  sample.soc = batterySoc;
  sample.red = analogRead(0) * (3.3f / 4095.0f);
  sample.yellow = analogRead(2) * (3.3f / 4095.0f);
  sample.green = analogRead(1) * (3.3f / 4095.0f);
}

// --- Event timestamps: opening and measurement times describe different events ---
String lastOpenedText() {
  if (retained.haveOpened && validTime()) {
    const time_t opened = time(nullptr) - (monotonicMs() - retained.lastOpenedMs) / 1000;
    struct tm local;
    localtime_r(&opened, &local);
    char text[20];
    strftime(text, sizeof(text), "%Y-%m-%d %H:%M", &local);
    return String(text);
  }
  Preferences preferences;
  if (!preferences.begin("relod", true)) return "Not recorded";
  String result = preferences.getString("last_opened", "Not recorded");
  preferences.end();
  return retained.haveOpened ? "Time unavailable" : result;
}

// Save only changed opening times to flash; this also works when Wi-Fi is skipped.
void persistOpenedTime() {
  if (!retained.haveOpened || !validTime()) return;
  const String opened = lastOpenedText();
  Preferences preferences;
  if (preferences.begin("relod", false)) {
    if (preferences.getString("last_opened", "") != opened) preferences.putString("last_opened", opened);
    preferences.end();
  }
}

// --- E-ink rendering: compose the screen and skip refreshes when content is unchanged ---
uint32_t hashText(const String& text) {
  uint32_t result = 2166136261UL;
  for (size_t i = 0; i < text.length(); ++i) result = (result ^ uint8_t(text[i])) * 16777619UL;
  return result;
}

String readingAge(bool valid, uint64_t capturedMs) {
  if (!valid) return "--";
  const uint64_t minutes = (monotonicMs() - capturedMs) / 60000;
  if (minutes == 0) return "<1m";
  if (minutes < 60) return String(static_cast<unsigned long>(minutes)) + "m";
  if (minutes < 1440) return String(static_cast<unsigned long>(minutes / 60)) + "h";
  return String(static_cast<unsigned long>(minutes / 1440)) + "d";
}

// Local time of the latest valid distance sample, independent of lid opening.
// Values last drawn on the screen. A reading replaces one only when it moves a full
// step away, so sensor jitter does not force a 22-40 s e-ink refresh.
RTC_DATA_ATTR float shownTemperature = NAN, shownHumidity = NAN;
RTC_DATA_ATTR char shownTemperatureUnit = 0;

float stableReading(float value, float& shown, float step, char unit, char& shownUnit) {
  if (!std::isfinite(shown) || unit != shownUnit || std::fabs(value - shown) >= step) {
    shown = std::round(value / step) * step;
    shownUnit = unit;
  }
  return shown;
}

String lastMeasuredText() {
  if (!retained.haveLastGood) return "Not yet";
  // Without a clock, keep this text constant: an "Xm ago" age changes every minute
  // and would force a 22 s e-ink refresh on every wake.
  if (!validTime()) return "time unknown";
  // Day and part of day only: a new 3-hourly reading changes the screen (and costs
  // a 22-40 s e-ink refresh) only when this wording changes.
  const time_t now = time(nullptr);
  const time_t measured = now - (monotonicMs() - retained.lastGood.capturedMs) / 1000;
  struct tm local, today;
  localtime_r(&measured, &local);
  localtime_r(&now, &today);
  const char* part = local.tm_hour < 12 ? "morning" : (local.tm_hour < 18 ? "afternoon" : "evening");
  const int days = (today.tm_year - local.tm_year) * 366 + (today.tm_yday - local.tm_yday);
  if (days == 0) return String("today, ") + part;
  if (days == 1) return String("yesterday, ") + part;
  char text[12];
  strftime(text, sizeof(text), "%b %d", &local);
  return String(text) + ", " + part;
}

void displayText(String text, int16_t x, int16_t y, uint16_t maxWidth,
                 const GFXfont* font = &FreeSans9pt7b) {
  display.setFont(font);
  display.setTextSize(1);
  int16_t left, top;
  uint16_t width, height;
  display.getTextBounds(text, 0, 0, &left, &top, &width, &height);
  if (width > maxWidth) {
    do {
      text.remove(text.length() - 1);
      display.getTextBounds(text + "...", 0, 0, &left, &top, &width, &height);
    } while (text.length() && width > maxWidth);
    text += "...";
  }
  // Align the ink, including fonts with a negative left bearing.
  display.setCursor(x - left, y);
  display.print(text);
}

void displayStatusIcons(bool wifiAvailable, int batteryFill, bool charging) {
  static const uint8_t wifiIcon[] = {
      0x00, 0x00, 0x0F, 0xF0, 0x3F, 0xFC, 0x70, 0x0E,
      0xC0, 0x03, 0x00, 0x00, 0x07, 0xE0, 0x1F, 0xF8,
      0x38, 0x1C, 0x00, 0x00, 0x03, 0xC0, 0x07, 0xE0,
      0x03, 0xC0, 0x01, 0x80, 0x00, 0x00, 0x00, 0x00};
  display.drawBitmap(186, 6, wifiIcon, 16, 16, EPD_WHITE);
  if (!wifiAvailable) {
    // Clear either side of the slash so it remains legible across the arcs.
    display.drawLine(185, 7, 201, 23, EPD_BLACK);
    display.drawLine(187, 5, 203, 21, EPD_BLACK);
    display.drawLine(186, 6, 202, 22, EPD_WHITE);
  }
  display.drawRect(220, 7, 23, 13, EPD_WHITE);
  display.fillRect(243, 11, 3, 5, EPD_WHITE);
  if (batteryFill > 0) display.fillRect(222, 9, batteryFill, 9, EPD_WHITE);
  if (batteryFill < 0) displayText("?", 228, 9, 6, nullptr);
  if (charging) {
    display.fillTriangle(214, 5, 208, 14, 213, 14, EPD_WHITE);
    display.fillTriangle(211, 22, 217, 11, 212, 11, EPD_WHITE);
  }
}

String defaultDisplayName() {
  String suffix = deviceId.substring(deviceId.length() - 5);
  suffix.replace(":", "");
  suffix.toUpperCase();
  return "RELOD-" + suffix;
}

uint16_t displayTextWidth(const String& text, const GFXfont* font) {
  int16_t left, top;
  uint16_t width, height;
  display.setFont(font);
  display.setTextSize(1);
  display.getTextBounds(text, 0, 0, &left, &top, &width, &height);
  return width;
}

void displayCoffeeTitle(const String& text, int16_t x, int16_t baseline, uint16_t width) {
  const GFXfont* font = &FreeSansBold9pt7b;
  if (displayTextWidth(text, font) > width) {
    for (int split = text.lastIndexOf(' '); split > 0; split = text.lastIndexOf(' ', split - 1)) {
      const String first = text.substring(0, split);
      if (displayTextWidth(first, font) <= width) {
        displayText(first, x, baseline, width, font);
        displayText(text.substring(split + 1), x, baseline + 17, width, font);
        return;
      }
    }
  }
  displayText(text, x, baseline, width, font);
}

// Split "first, rest" into two lines; text without ", " stays on the first line.
void splitPair(const String& text, String& first, String& rest) {
  const int comma = text.indexOf(", ");
  first = comma < 0 ? text : text.substring(0, comma);
  rest = comma < 0 ? String() : text.substring(comma + 2);
  if (first.length()) first.setCharAt(0, toupper(first[0]));
}

// Opened text is "YYYY-MM-DD HH:MM" (or a fallback word): big time, small day.
void splitOpened(const String& text, String& clock, String& day) {
  if (text.length() == 16 && text[4] == '-' && text[13] == ':') {
    clock = text.substring(11);
    const time_t now = time(nullptr);
    struct tm today;
    localtime_r(&now, &today);
    char todayText[11], yesterdayText[11];
    strftime(todayText, sizeof(todayText), "%Y-%m-%d", &today);
    const time_t earlier = now - 86400;
    struct tm yesterday;
    localtime_r(&earlier, &yesterday);
    strftime(yesterdayText, sizeof(yesterdayText), "%Y-%m-%d", &yesterday);
    const String date = text.substring(0, 10);
    day = date == todayText ? "today" : (date == yesterdayText ? "yesterday" : date);
  } else {
    clock = text;
    day = "";
  }
}

// Bottom card: two framed tiles (Opened | Measured) that exactly fill the info
// refresh band, so a band refresh reads as one widget updating rather than a glitch.
void drawStatusCard(bool showClimate, const String& temp, const String& humidity,
                    const String& state, const String& network, const String& measured,
                    const String& opened, bool lowBattery, uint16_t alertColor) {
  constexpr int16_t top = 76, bottom = 121, divider = 125;
  display.drawRect(3, top, 244, bottom - top + 1, EPD_BLACK);
  display.drawLine(divider, top + 3, divider, bottom - 3, EPD_BLACK);
  String openedClock, openedDay, measuredDay, measuredPart;
  splitOpened(opened, openedClock, openedDay);
  splitPair(measured, measuredDay, measuredPart);
  display.setTextColor(alertColor);
  displayText("OPENED", 8, top + 3, 112, nullptr);
  displayText("MEASURED", divider + 5, top + 3, 112, nullptr);
  display.setTextColor(EPD_BLACK);
  displayText(openedClock, 8, top + 25, 112, &FreeSansBold9pt7b);
  displayText(measuredDay, divider + 5, top + 25, 112, &FreeSansBold9pt7b);
  displayText(openedDay, 8, top + 28, 112, nullptr);
  displayText(measuredPart, divider + 5, top + 28, 112, nullptr);
  // Bottom line, left: what needs attention (battery first, then a lid/range problem).
  const bool normalState = state == "Lid ready - measured";
  if (lowBattery || !normalState) {
    display.setTextColor(lowBattery ? alertColor : EPD_BLACK);
    displayText(lowBattery ? "LOW BATTERY" : state, 8, top + 37, 112, nullptr);
    display.setTextColor(EPD_BLACK);
  }
  // Bottom line, right: climate (unless the kitchen layout already shows it) and Wi-Fi.
  String shortTemp = temp;
  shortTemp.replace("Temp ", "");
  String shortHumidity = humidity;
  shortHumidity.replace("RH ", "");
  String shortNetwork = network == "Wi-Fi sleeping" ? String() :
      (network == "Wi-Fi connected" ? String("Wi-Fi") : network);
  String line = showClimate ? shortTemp + " " + shortHumidity : String();
  if (shortNetwork.length()) line += (line.length() ? "  " : "") + shortNetwork;
  displayText(line, divider + 5, top + 37, 112, nullptr);
}

void drawDisplayContent(relod::DisplayLayout layout, const String& coffee, const String& temp,
                        const String& humidity, const String& state, const String& network,
                        const String& measured, const String& opened, bool lowBattery) {
  constexpr uint16_t yellow = RELOD_EPD_JD79661 ? EPD_YELLOW : EPD_WHITE;
  constexpr uint16_t red = RELOD_EPD_JD79661 ? EPD_RED : EPD_BLACK;
  display.setTextColor(EPD_BLACK);
  switch (layout) {
    case relod::DisplayLayout::CoffeeLabel:
      display.fillRect(6, 29, 41, 10, yellow);
      displayText("COFFEE", 8, 31, 36, nullptr);
      displayCoffeeTitle(coffee, 6, 53, 238);
      break;
    case relod::DisplayLayout::KitchenDashboard:
      display.fillRect(5, 29, 117, 24, yellow);
      display.fillRect(128, 29, 117, 24, yellow);
      displayText(temp, 10, 46, 107, &FreeSansBold9pt7b);
      displayText(humidity, 133, 46, 107, &FreeSansBold9pt7b);
      displayText(coffee, 6, 68, 238, &FreeSansBold9pt7b);
      break;
    case relod::DisplayLayout::ShelfTag:
      display.fillRect(4, 29, 242, 42, yellow);
      display.fillRect(4, 29, 3, 42, red);
      displayText("COFFEE INSIDE", 11, 30, 180, nullptr);
      displayCoffeeTitle(coffee, 11, 52, 229);
      break;
  }
  drawStatusCard(layout != relod::DisplayLayout::KitchenDashboard, temp, humidity, state,
                 network, measured, opened, lowBattery, red);
}

void renderDisplay(const String& stateText, const String& setupSsid = "") {
  if (monotonicMs() < retained.displayRetryMs) {
    if (RELOD_DEBUG) Serial.println("E-ink refresh skipped: backoff");
    return;
  }
  readCharger();
  const bool portal = !setupSsid.isEmpty();
  if (!portal) {
    stateText.toCharArray(retained.displayState, sizeof(retained.displayState));
    ssidForDisplay.toCharArray(retained.displaySsid, sizeof(retained.displaySsid));
    retained.displayConnected = connectedForDisplay;
    retained.displayWifiAttempted = wifiAttemptedForDisplay;
  }
  const auto& prefs = retained.displayPreferences;
  const auto& climateReading = retained.climate;
  const String temp = climateReading.valid ? String(int(stableReading(
      relod::displayTemperature(climateReading.temperature, prefs.temperatureUnit),
      shownTemperature, 1.0f, prefs.temperatureUnit, shownTemperatureUnit))) : "--";
  const String name = prefs.name[0] ? String(prefs.name) : defaultDisplayName();
  const String coffee = prefs.coffee[0] ? String(prefs.coffee) : "Coffee not set";
  char percent = '%';
  const String humidity = climateReading.valid ?
      String(int(stableReading(climateReading.humidity, shownHumidity, 5.0f, '%', percent))) : "--";
  const float soc = std::isfinite(batterySoc) ? batterySoc :
      (retained.haveLastGood ? retained.lastGood.soc : NAN);
  const int batteryFill = charger.state == relod::ChargerState::Full ? 19 :
      (std::isfinite(soc) ? int(constrain(soc, 0.0f, 100.0f) * 19 / 100 + 0.5f) : -1);
  const bool charging = charger.state == relod::ChargerState::Charging;
  const bool wifiAvailable = portal || connectedForDisplay;
  const String opened = lastOpenedText();
  const String network = portal ? "Wi-Fi setup: " + setupSsid :
      (connectedForDisplay ? (prefs.showWifiName ? "Wi-Fi " + ssidForDisplay : "Wi-Fi connected") :
       (wifiAttemptedForDisplay ? "Wi-Fi offline" : "Wi-Fi sleeping"));
  const String measured = lastMeasuredText();
  const bool lowBattery = std::isfinite(soc) && soc <= 20 && !charging &&
      charger.state != relod::ChargerState::Full;
  // Hash each screen region separately so only changed regions are refreshed. The
  // frame (name, coffee, layout, setup portal) needs a full refresh when it changes.
  const bool kitchen = prefs.layout == relod::DisplayLayout::KitchenDashboard;
  const String climateText = temp + prefs.temperatureUnit + "|" + humidity;
  const uint32_t frameHash = hashText((portal ? "portal|" + setupSsid : String("screen")) + "|" +
      String(prefs.revision) + "|" + name + "|" + coffee + "|" + String(static_cast<int>(prefs.layout)));
  const uint32_t headerHash = hashText(String(batteryFill) + (wifiAvailable ? "|wifi-on" : "|wifi-off") +
      (charging ? "|charging" : "|not-charging"));
  const uint32_t tempHash = hashText(kitchen ? climateText : String("-"));
  const uint32_t infoHash = hashText((kitchen ? String("-") : climateText) + "|" + network + "|" +
      measured + "|" + opened + "|" + stateText + (lowBattery ? "|low" : "|normal"));
  const bool frameChanged = frameHash != retained.displayFrameHash;
  relod::ScreenBand dirty{1, 0};
  if (headerHash != retained.displayHeaderHash) dirty = relod::unionBand(dirty, relod::kHeaderBand);
  if (tempHash != retained.displayTempHash) dirty = relod::unionBand(dirty, relod::kKitchenTempBand);
  if (infoHash != retained.displayInfoHash) dirty = relod::unionBand(dirty, relod::kInfoBand);
  // Say which regions changed, and which info fields, so redraws can be traced.
  static RTC_DATA_ATTR uint32_t lastInfoParts[6];
  const uint32_t infoParts[6] = {hashText(climateText), hashText(network), hashText(measured),
      hashText(opened), hashText(stateText), lowBattery ? 1u : 0u};
  static const char* const kInfoPartNames[6] = {"climate", "network", "measured", "opened", "state", "battery-low"};
  String why = coldBoot ? "coldboot " : "";
  if (frameChanged) why += "frame ";
  if (headerHash != retained.displayHeaderHash) why += "header ";
  if (tempHash != retained.displayTempHash) why += "temp ";
  if (infoHash != retained.displayInfoHash) {
    why += "info(";
    bool first = true;
    for (int i = 0; i < 6; ++i) {
      if (infoParts[i] == lastInfoParts[i]) continue;
      if (!first) why += ",";
      why += kInfoPartNames[i];
      first = false;
    }
    why += ") ";
  }
  memcpy(lastInfoParts, infoParts, sizeof(infoParts));
  why.trim();
  if (why.isEmpty()) why = "none";
  Serial.printf("Display regions changed: %s\n", why.c_str());
  if (!coldBoot && !frameChanged && dirty.empty()) {
    if (RELOD_DEBUG) Serial.println("E-ink refresh skipped: unchanged");
    retained.displayedCharger = charger.state;
    return;
  }
  const bool fullRefresh = relod::needsFullRefresh(coldBoot, portal, frameChanged,
      retained.displayPartialCount, RELOD_EPD_JD79661);
  snprintf(refreshWhy, sizeof(refreshWhy), "%s%s", fullRefresh ? "full:" : "band:", why.c_str());
  Serial.flush(); // Light sleep during the refresh can drop USB serial.
  if (!displayReady) {
    SPI.begin(19, -1, 4, 5);
    display.begin();
    displayReady = true;
  }
  display.clearBuffer();
  display.setTextWrap(false);
  display.fillRect(0, 0, display.width(), 26, EPD_BLACK);
  display.setTextColor(EPD_WHITE);
  displayText(name, 6, 18, 171, &FreeSansBold9pt7b);
  displayStatusIcons(wifiAvailable, batteryFill, charging);
  if (portal) {
    display.setTextColor(EPD_BLACK);
    displayText("Wi-Fi setup", 6, 52, 238, &FreeSansBold9pt7b);
    displayText("Connect to " + setupSsid, 6, 75, 238, nullptr);
    displayText("Open 192.168.4.1", 6, 90, 238, nullptr);
  } else {
    const String temperature = "Temp " + temp + " " + prefs.temperatureUnit;
    drawDisplayContent(prefs.layout, coffee, temperature, "RH " + humidity + "%",
                       stateText, network, measured, opened, lowBattery);
  }
#if RELOD_EPD_JD79661
  if (!fullRefresh) {
    display.displayBand(dirty);
  } else
#endif
  {
    // The installed EPD API defaults to display(false), which leaves it awake.
    display.display(true);
  }
  const auto outcome = display.timedOut ? Health::BusyTimeout :
      (display.refreshBusySeen ? Health::BusyCleared : Health::NoBusySeen);
  wakeHealth.set(Subsystem::Epd, outcome);
  if (RELOD_DEBUG) {
    if (fullRefresh) Serial.printf("E-ink full refresh: %s, update=%lu ms\n",
        relod::healthText(outcome), static_cast<unsigned long>(display.refreshMs));
    else Serial.printf("E-ink window refresh rows %d-%d: %s, update=%lu ms\n", dirty.top,
        dirty.bottom, relod::healthText(outcome), static_cast<unsigned long>(display.refreshMs));
  }
  if (display.timedOut) {
    if (retained.displayFailures < 255) ++retained.displayFailures;
    ++retained.displayTimeouts;
    const uint64_t backoff = relod::displayBackoffMs(retained.displayFailures);
    retained.displayRetryMs = monotonicMs() + backoff;
    Serial.printf("E-ink BUSY timeout #%u; next refresh attempt in %lu s.\n",
        static_cast<unsigned>(retained.displayFailures), static_cast<unsigned long>(backoff / 1000));
    retained.displayFrameHash = 0; // Panel state unknown: the next refresh is a full one.
  } else {
    retained.displayFailures = 0;
    retained.displayFrameHash = frameHash;
    retained.displayHeaderHash = headerHash;
    retained.displayTempHash = tempHash;
    retained.displayInfoHash = infoHash;
    retained.displayPartialCount = fullRefresh ? 0 :
        static_cast<uint8_t>(retained.displayPartialCount + 1);
    retained.displayedCharger = charger.state;
    if (!portal && outcome == Health::BusyCleared) {
      retained.displayedPreferencesRevision = prefs.revision;
    }
  }
}

// --- Networking: bounded connection attempts, saved credentials, and clock sync ---
bool connectWiFi() {
  wifiAttemptedForDisplay = true;
  const uint32_t started = millis();
  WiFi.mode(WIFI_STA);
  WiFiManager wm;
  wm.setConnectTimeout(8);
  wm.setConfigPortalTimeout(180);
  wm.setAPClientCheck(false);
  wm.setWebPortalClientCheck(false);
  // A deliberate reset/power cycle is the recovery path. Ordinary deep-sleep
  // wakes never open a hotspot, even if no credentials have been saved yet.
  wm.setEnableConfigPortal(coldBoot);
  wm.setAPCallback([](WiFiManager* manager) {
    const String name = manager->getConfigPortalSSID();
    Serial.println("Setup AP: " + name + " / password: password / 192.168.4.1");
    renderDisplay("Wi-Fi setup", name);
  });
  String suffix = deviceId;
  suffix.replace(":", "");
  const String apName = "relod-" + suffix.substring(8);
  const bool connected = wm.autoConnect(apName.c_str(), "password");
  wifiConnectMs = millis() - started;
  connectedForDisplay = connected && WiFi.status() == WL_CONNECTED;
  wakeHealth.set(Subsystem::Wifi, connectedForDisplay ? Health::Ok : Health::ConnectFailed);
  if (connectedForDisplay) {
    ssidForDisplay = WiFi.SSID();
    rssiForDisplay = WiFi.RSSI();
    WiFi.setSleep(true); // Test energy per report on the deployment router.
  }
  return connectedForDisplay;
}

void stopWiFi() {
  if (WiFi.getMode() != WIFI_OFF) {
    WiFi.disconnect(true, false); // Retain credentials.
    WiFi.mode(WIFI_OFF);
  }
}

void syncClockIfDue() {
  if (monotonicMs() < retained.timeSyncDueMs) return;
  retained.timeSyncDueMs = monotonicMs() + 6ULL * 60 * 60 * 1000;
  timeSynced = false;
  sntp_set_time_sync_notification_cb([](struct timeval*) { timeSynced = true; });
  configTzTime(kTimeZone, "pool.ntp.org", "time.nist.gov");
  const uint32_t started = millis();
  while (!timeSynced && millis() - started < relod::kClockSyncWaitMs) delay(20);
  esp_sntp_stop();
  wakeHealth.set(Subsystem::Clock, timeSynced ? Health::Ok : Health::SyncFailed);
  // After a miss, try again on a later network wake instead of six hours from now.
  retained.timeSyncDueMs = monotonicMs() + (timeSynced ? kDayMs : relod::kClockRetryMs);
}

// Fallback clock: the measurement server's HTTP Date header (one-second precision).
void setClockFromHttpDate(const String& header) {
  if (validTime() || header.isEmpty()) return;
  int64_t unixSeconds = 0;
  if (!relod::parseHttpDate(header.c_str(), unixSeconds)) return;
  const timeval now{static_cast<time_t>(unixSeconds), 0};
  if (settimeofday(&now, nullptr) != 0) return;
  wakeHealth.set(Subsystem::Clock, Health::Ok);
  Serial.println("Clock set from server Date header.");
}

// --- Reporting: preserve sample identity and keep failed uploads queued for later ---
void configureHttp(HTTPClient& http, WiFiClientSecure& client) {
  // Preserves v7's transport policy. Validating server certificates is a
  // separate deployment prerequisite; SHA-256 is not server authentication.
  client.setInsecure();
  client.setHandshakeTimeout(5); // seconds, unlike HTTPClient's millisecond API
  client.setTimeout(3000);
  http.setConnectTimeout(4000);
  http.setTimeout(3000);
  http.setReuse(false);
}

bool configureOtaHttp(HTTPClient& http, WiFiClientSecure& client) {
  if (!validTime()) return false; // Certificate validity needs a plausible clock.
  client.setCACert(otaRoots);
  client.setHandshakeTimeout(5);
  client.setTimeout(3000);
  http.setConnectTimeout(4000);
  http.setTimeout(3000);
  http.setReuse(false);
  http.setFollowRedirects(HTTPC_DISABLE_FOLLOW_REDIRECTS);
  return true;
}

String sampleBody(const Sample& sample, String& id) {
  char suffix[32];
  snprintf(suffix, sizeof(suffix), "-%08lx-%lu", static_cast<unsigned long>(retained.session),
           static_cast<unsigned long>(sample.sequence));
  id = deviceId + suffix;
  JsonDocument doc;
  doc["device_id"] = deviceId;
  doc["firmware_version"] = kVersion;
  doc["temperature"] = sample.temperature;
  doc["humidity"] = sample.humidity;
  doc["voltage"] = sample.voltage;
  doc["soc"] = sample.soc;
  doc["voltage_red"] = sample.red;
  doc["voltage_yellow"] = sample.yellow;
  doc["voltage_green"] = sample.green;
  doc["acceleration_x"] = sample.acceleration.x;
  doc["acceleration_y"] = sample.acceleration.y;
  doc["acceleration_z"] = sample.acceleration.z;
  JsonArray grid = doc["distance_mm"].to<JsonArray>();
  for (const auto value : sample.distance) grid.add(value);
  const uint64_t age = (monotonicMs() - sample.capturedMs) / 1000;
  doc["schema_version"] = "2";
  doc["measurement_id"] = id;
  doc["measurement_sequence"] = sample.sequence;
  doc["measurement_age_s"] = age;
  if (validTime()) doc["measured_at_unix_s"] = static_cast<int64_t>(time(nullptr)) - age;
  else doc["measured_at_unix_s"] = nullptr;
  doc["distance_fresh"] = sample.sequence == retained.sequence && age < 60;
  doc["distance_valid_count"] = sample.validZones;
  doc["lid_horizontal"] = true;
  doc["lid_stable"] = true;
  doc["skipped_measurements"] = retained.skipped;
  doc["queue_dropped"] = retained.pending.dropped;
  doc["queue_depth"] = retained.pending.count;
  doc["wifi_connect_ms"] = wifiConnectMs;
  doc["wifi_rssi_dbm"] = rssiForDisplay;
  doc["previous_http_status"] = retained.lastHttpStatus;
  doc["previous_post_ms"] = retained.lastPostMs;
  doc["previous_awake_ms"] = retained.lastAwakeMs;
  doc["display_timeouts"] = retained.displayTimeouts;
  doc["display_health"] = relod::healthText(retained.health.get(Subsystem::Epd));
  doc["motion_arm_failures"] = retained.motionArmFailures;
  String body;
  serializeJson(doc, body);
  return body;
}

#ifdef RELOD_TRACA_HOST
void sendPendingTraca(uint32_t networkStarted);
#endif

void sendPending(uint32_t networkStarted) {
#ifdef RELOD_TRACA_HOST
  sendPendingTraca(networkStarted);
  return;
#endif
  // Total two POST attempts per wake, including backlog. No endless flush on
  // reconnect. Original sample IDs and timestamps survive all retries.
  uint8_t attempts = 0;
  while (retained.pending.count && attempts < 2 && millis() - networkStarted < kNetworkBudgetMs - 12000) {
    String id;
    const String body = sampleBody(retained.pending.items[0], id);
    WiFiClientSecure client;
    HTTPClient http;
    configureHttp(http, client);
    if (!http.begin(client, kMeasurementUrl)) break;
    http.addHeader("Content-Type", "application/json");
    http.addHeader("Idempotency-Key", id); // Server support required for dedup.
    const char* collected[] = {"Date"};
    http.collectHeaders(collected, 1);
    const uint32_t started = millis();
    const int status = http.POST(body);
    if (status > 0) setClockFromHttpDate(http.header("Date"));
    retained.lastPostMs = millis() - started;
    retained.lastHttpStatus = status;
    ++attempts;
    http.end();
    Serial.printf("POST %s: %d (%lu ms)\n", id.c_str(), status,
                  static_cast<unsigned long>(retained.lastPostMs));
    if (relod::successfulHttp(status)) {
      retained.pending.pop();
    } else {
      if (!relod::retryableHttp(status) || attempts == 2 || status == 429) break;
      if (millis() - networkStarted >= kNetworkBudgetMs - 12250) break;
      delay(250);
    }
  }
}

// --- OTA: bounded downloads, board/version checks, and SHA-256 verification ---
bool readSmallBody(HTTPClient& http, String& body, size_t maxBytes = 4096,
                   uint32_t timeoutMs = 4000) {
  const int length = http.getSize();
  // HTTP/1.0 supplies a length or close-delimited body.
  if (length >= 0 && static_cast<size_t>(length) > maxBytes) return false;
  auto* stream = http.getStreamPtr();
  const uint32_t started = millis();
  while (millis() - started < timeoutMs) {
    while (stream->available()) {
      if (body.length() >= maxBytes) return false;
      const int c = stream->read();
      if (c < 0) break;
      body += static_cast<char>(c);
      if (length >= 0 && body.length() == static_cast<size_t>(length)) return true;
      if (millis() - started >= timeoutMs) return false;
    }
    if (!stream->connected()) return length < 0 || body.length() == static_cast<size_t>(length);
    delay(1);
  }
  return false;
}

#ifdef RELOD_TRACA_HOST
// --- TRACA: authenticated batch upload with per-sample receipts ---
String tracaToken() {
  Preferences saved;
  if (!saved.begin(kTracaNamespace, true)) return "";
  const String token = saved.getString("token");
  saved.end();
  return relod::traca::validToken(token.c_str(), token.length()) ? token : "";
}

// Cold boot with a USB host attached: accept "traca-token <token>" or "traca-clear"
// for a few seconds. The token is never echoed. Use scripts/traca_provision.py.
void tracaProvisionWindow() {
  const uint32_t started = millis();
  while (!Serial && millis() - started < 3000) delay(20);
  if (!Serial) return;
  Serial.printf("TRACA_PROVISION_READY host=%s token=%s\n", RELOD_TRACA_HOST,
                tracaToken().isEmpty() ? "missing" : "present");
  String line;
  while (millis() - started < kTracaProvisionWindowMs) {
    while (Serial.available()) {
      const int c = Serial.read();
      if (c == '\r') continue;
      if (c != '\n') {
        if (line.length() < 128) line += static_cast<char>(c);
        continue;
      }
      line.trim();
      if (line.startsWith("traca-token ")) {
        const String token = line.substring(12);
        if (!relod::traca::validToken(token.c_str(), token.length())) {
          Serial.println("TRACA_TOKEN_INVALID");
        } else {
          Preferences saved;
          const bool ok = saved.begin(kTracaNamespace, false) &&
                          saved.putString("token", token) == token.length();
          saved.end();
          Serial.println(ok && tracaToken() == token ? "TRACA_TOKEN_SAVED" : "TRACA_TOKEN_SAVE_FAILED");
          return;
        }
      } else if (line == "traca-clear") {
        Preferences saved;
        if (saved.begin(kTracaNamespace, false)) saved.remove("token");
        saved.end();
        Serial.println("TRACA_TOKEN_CLEARED");
        return;
      }
      line = "";
    }
    delay(20);
  }
}

constexpr size_t kTracaBatch = sizeof(retained.pending.items) / sizeof(retained.pending.items[0]);
static_assert(kTracaBatch <= 10, "TRACA accepts at most ten observations per request");

void sendPendingTraca(uint32_t networkStarted) {
  if (!retained.pending.count || !validTime()) return; // TLS and measuredAt need a clock.
  if (millis() - networkStarted >= kNetworkBudgetMs - 12000) return;
  const String token = tracaToken();
  if (token.isEmpty()) {
    Serial.println("TRACA: no device token; samples stay queued.");
    return;
  }
  const int64_t now = static_cast<int64_t>(time(nullptr));
  JsonDocument doc;
  doc["schemaVersion"] = 1;
  JsonArray observations = doc["observations"].to<JsonArray>();
  char ids[kTracaBatch][40] = {};
  bool included[kTracaBatch] = {};
  for (uint8_t i = 0; i < retained.pending.count; ++i) {
    Sample& sample = retained.pending.items[i];
    // Freeze a capture time once the clock is known, so retries hash identically.
    if (sample.measuredUnix < relod::traca::kEarliestUnix) {
      sample.measuredUnix = now - static_cast<int64_t>((monotonicMs() - sample.capturedMs) / 1000);
    }
    char measuredAt[24];
    if (!relod::traca::sendable(sample.measuredUnix, now) ||
        !relod::traca::isoUtc(sample.measuredUnix, measuredAt, sizeof(measuredAt)) ||
        !relod::traca::sampleId(deviceId.c_str(), retained.session, sample.sequence, ids[i],
                                sizeof(ids[i]))) {
      continue;
    }
    included[i] = true;
    JsonObject o = observations.add<JsonObject>();
    o["sampleId"] = ids[i];
    o["measuredAt"] = measuredAt;
    o["firmwareVersion"] = kVersion;
    o["hardwareProfile"] = relod::traca::kHardwareProfile;
    JsonObject distance = o["distance"].to<JsonObject>();
    distance["unit"] = "mm";
    JsonArray zones = distance["zones"].to<JsonArray>();
    for (const auto mm : sample.distance) {
      if (relod::traca::zoneUsable(mm)) zones.add(mm);
      else zones.add(nullptr);
    }
    distance["quality"] = sample.validZones >= kMinValidZones ? "usable" : "invalid";
    JsonObject environment = o["environment"].to<JsonObject>();
    if (relod::traca::inRange(sample.temperature, -40, 125)) environment["temperatureC"] = sample.temperature;
    else environment["temperatureC"] = nullptr;
    if (relod::traca::inRange(sample.humidity, 0, 100)) environment["relativeHumidityPct"] = sample.humidity;
    else environment["relativeHumidityPct"] = nullptr;
    JsonObject power = o["battery"].to<JsonObject>();
    if (relod::traca::inRange(sample.voltage, 0.01f, 6)) power["voltageV"] = sample.voltage;
    else power["voltageV"] = nullptr;
    if (std::isfinite(sample.soc) && sample.soc >= 0 && relod::traca::inRange(sample.voltage, 0.01f, 6))
      power["stateOfChargePct"] = relod::traca::clampPercent(sample.soc);
    else power["stateOfChargePct"] = nullptr;
  }
  if (observations.size() == 0) {
    // Nothing TRACA would accept (too old or no time). Drop stale samples so they never block.
    while (retained.pending.count &&
           now - retained.pending.items[0].measuredUnix > relod::traca::kMaxSampleAgeS) {
      retained.pending.pop();
    }
    return;
  }
  String body;
  serializeJson(doc, body);
  WiFiClientSecure client;
  HTTPClient http;
  client.setCACert(tracaRoots);
  client.setHandshakeTimeout(5);
  client.setTimeout(3000);
  http.setConnectTimeout(4000);
  http.setTimeout(3000);
  http.setReuse(false);
  http.setFollowRedirects(HTTPC_DISABLE_FOLLOW_REDIRECTS);
  if (!http.begin(client, kTracaObservationsUrl)) return;
  http.addHeader("Content-Type", "application/json");
  http.addHeader("Authorization", "Bearer " + token);
  const uint32_t started = millis();
  const int status = http.POST(body);
  retained.lastPostMs = millis() - started;
  retained.lastHttpStatus = status;
  String response;
  const bool haveBody = status == 200 && readSmallBody(http, response, 4096);
  http.end();
  Serial.printf("TRACA POST %u samples: %d (%lu ms)\n", static_cast<unsigned>(observations.size()),
                status, static_cast<unsigned long>(retained.lastPostMs));
  if (status == 401 || status == 403) {
    Serial.println("TRACA: device token refused; reprovision over USB. Samples stay queued.");
    return;
  }
  if (!haveBody) return;
  JsonDocument parsed;
  if (deserializeJson(parsed, response) || !parsed["receipts"].is<JsonArray>()) return;
  bool drop[kTracaBatch] = {};
  for (JsonObject receipt : parsed["receipts"].as<JsonArray>()) {
    const char* id = receipt["sampleId"] | "";
    const auto outcome = relod::traca::classifyReceipt(receipt["status"].as<const char*>());
    for (uint8_t i = 0; i < retained.pending.count; ++i) {
      if (!included[i] || strcmp(ids[i], id) != 0) continue;
      if (outcome == relod::traca::Receipt::Unknown) break;
      drop[i] = true;
      if (outcome == relod::traca::Receipt::Dropped)
        Serial.printf("TRACA dropped %s: %s\n", id, receipt["code"] | "unknown");
    }
  }
  uint8_t kept = 0;
  for (uint8_t i = 0; i < retained.pending.count; ++i) {
    if (!drop[i]) retained.pending.items[kept++] = retained.pending.items[i];
  }
  retained.pending.count = kept;
}
#endif

bool decodeDisplayPreferences(const String& body, relod::DisplayPreferences& out) {
  if (body.length() > kDisplaySettingsMaxBytes) return false;
  JsonDocument doc;
  if (deserializeJson(doc, body, DeserializationOption::NestingLimit(3)) ||
      !doc["schema_version"].is<int>() || doc["schema_version"].as<int>() != 1 ||
      !doc["revision"].is<uint32_t>() || !doc["revision"].as<uint32_t>() ||
      !doc["show_wifi_name"].is<bool>()) return false;

  const auto name = doc["display_name"].as<JsonString>();
  const auto coffee = doc["coffee_label"].as<JsonString>();
  const auto layout = doc["layout"].as<JsonString>();
  const auto unit = doc["temperature_unit"].as<JsonString>();
  auto candidate = relod::defaultDisplayPreferences();
  if (layout.isNull() || std::strlen(layout.c_str()) != layout.size() ||
      !relod::readDisplayLayout(layout.c_str(), candidate.layout) ||
      unit.size() != 1 || (unit.c_str()[0] != 'C' && unit.c_str()[0] != 'F') ||
      !relod::copyDisplayText(name.c_str(), name.size(), candidate.name) ||
      !relod::copyDisplayText(coffee.c_str(), coffee.size(), candidate.coffee)) return false;

  candidate.revision = doc["revision"].as<uint32_t>();
  candidate.showWifiName = doc["show_wifi_name"].as<bool>();
  candidate.temperatureUnit = unit.c_str()[0];
  out = candidate;
  return true;
}

void loadDisplayPreferences() {
  retained.displayPreferences = relod::defaultDisplayPreferences();
  Preferences saved;
  if (!saved.begin(kDisplayPreferencesNamespace, true)) return;
  const String body = saved.getString("snapshot");
  saved.end();
  decodeDisplayPreferences(body, retained.displayPreferences);
}

void syncDisplayPreferences(uint32_t networkStarted) {
#ifdef RELOD_TRACA_HOST
  (void)networkStarted;
  return; // TRACA has no display-settings check-in yet; keep the saved snapshot.
#endif
  if (!validTime() || millis() - networkStarted + kDisplaySettingsBudgetMs >= kNetworkBudgetMs) return;
  Preferences saved;
  if (!saved.begin(kDisplayPreferencesNamespace, true)) return;
  const String token = saved.getString("token");
  saved.end();
  if (!relod::validDisplayCredential(token.c_str(), token.length())) return;

  WiFiClientSecure client;
  HTTPClient http;
  if (!configureOtaHttp(http, client)) return; // Same verified trust roots as the OTA host.
  client.setHandshakeTimeout(3);
  http.setConnectTimeout(2000);
  http.setTimeout(1500);
  http.useHTTP10(true);
  if (!http.begin(client, kDisplaySettingsUrl)) return;
  http.addHeader("Content-Type", "application/json");
  http.addHeader("Authorization", "Bearer " + token);

  JsonDocument report;
  report["device_id"] = deviceId;
  report["stored_revision"] = retained.displayPreferences.revision;
  report["displayed_revision"] = retained.displayedPreferencesRevision;
  String request;
  serializeJson(report, request);
  const int status = http.POST(request);
  String body;
  const bool received = status == HTTP_CODE_OK &&
      readSmallBody(http, body, kDisplaySettingsMaxBytes, 2000);
  http.end();
  if (!received) return;

  relod::DisplayPreferences next{};
  if (!decodeDisplayPreferences(body, next) || next.revision <= retained.displayPreferences.revision) return;
  if (!saved.begin(kDisplayPreferencesNamespace, false)) return;
  const bool persisted = saved.putString("snapshot", body) == body.length();
  saved.end();
  if (!persisted) return;
  retained.displayPreferences = next;
  Serial.printf("Display settings saved: revision %lu\n", static_cast<unsigned long>(next.revision));
}

bool installVerifiedFirmware(const String& url, const String& expectedHash, uint32_t expectedSize) {
  WiFiClientSecure client;
  HTTPClient http;
  if (!configureOtaHttp(http, client)) return false;
  if (!http.begin(client, url) || http.GET() != HTTP_CODE_OK) { http.end(); return false; }
  const int length = http.getSize();
  if (length <= 0 || static_cast<uint32_t>(length) != expectedSize ||
      expectedSize > ESP.getFreeSketchSpace() || !Update.begin(length)) {
    http.end();
    return false;
  }
  mbedtls_sha256_context context;
  mbedtls_sha256_init(&context);
  bool ok = mbedtls_sha256_starts(&context, 0) == 0;
  auto* stream = http.getStreamPtr();
  int remaining = length;
  const uint32_t started = millis();
  uint32_t lastProgress = started;
  uint8_t buffer[1024];
  while (ok && remaining > 0) {
    if (millis() - started >= 120000 || millis() - lastProgress >= 5000) { ok = false; break; }
    const size_t available = stream->available();
    if (!available) { delay(1); continue; }
    const size_t amount = min(min(available, sizeof(buffer)), static_cast<size_t>(remaining));
    const int read = stream->read(buffer, amount);
    if (read <= 0 || Update.write(buffer, read) != static_cast<size_t>(read)) { ok = false; break; }
    ok = mbedtls_sha256_update(&context, buffer, read) == 0;
    remaining -= read;
    lastProgress = millis();
  }
  uint8_t digest[32];
  if (ok) ok = mbedtls_sha256_finish(&context, digest) == 0;
  mbedtls_sha256_free(&context);
  char hex[65]{};
  if (ok) {
    for (size_t i = 0; i < sizeof(digest); ++i) snprintf(hex + 2 * i, 3, "%02x", digest[i]);
    ok = expectedHash.equalsIgnoreCase(hex);
  }
  if (ok) ok = Update.end() && Update.isFinished();
  if (!ok) Update.abort();
  http.end();
  return ok;
}

// Caller reserves the daily opportunity before attempting Wi-Fi, including failures.
Health checkFirmware() {
#ifdef RELOD_TRACA_HOST
  // relod.fly.dev OTA would replace this build with a relod.app image, and TRACA's
  // signed OTA is not implemented for this board. Flash TRACA builds over USB.
  return Health::NoUpdate;
#endif
  WiFiClientSecure client;
  HTTPClient http;
  if (!configureOtaHttp(http, client)) return Health::ClockInvalid;
  http.useHTTP10(true);
  String mac = deviceId;
  mac.replace(":", "");
  mac.toLowerCase();
  const String request = String(kMetadataUrl) + "?ota_protocol=2&device_id=" + mac +
      "&board=sparkfun_esp32c6_thing_plus&hardware_profile=" + RELOD_HARDWARE_PROFILE +
      "&version=" + kVersion;
  if (!http.begin(client, request) || http.GET() != HTTP_CODE_OK) {
    http.end();
    return Health::MetadataFailed;
  }
  String body;
  const bool read = readSmallBody(http, body);
  http.end();
  JsonDocument doc;
  if (!read || deserializeJson(doc, body)) return Health::MetadataFailed;
  const String board = doc["board"] | "";
  const String profile = doc["hardware_profile"] | "";
  if (board != "sparkfun_esp32c6_thing_plus" || profile != RELOD_HARDWARE_PROFILE ||
      !doc["rollout_enabled"].is<bool>()) return Health::MetadataInvalid;
  if (!doc["rollout_enabled"].as<bool>()) return Health::NoUpdate;
  if (!doc["size"].is<uint32_t>()) return Health::MetadataInvalid;
  const uint32_t size = doc["size"].as<uint32_t>();
  if (!size || size > ESP.getFreeSketchSpace()) return Health::MetadataInvalid;
  const String version = doc["version"] | "";
  const String url = doc["url"] | "";
  String hash = doc["sha256"] | "";
  if (hash.isEmpty()) hash = String(doc["hash"] | "");
  if (!url.startsWith("https://") || !relod::sha256Hex(hash.c_str())) return Health::MetadataInvalid;
  if (!relod::newerVersion(version.c_str(), kVersion)) return Health::NoUpdate;
  Serial.println("Downloading newer firmware with SHA-256 verification.");
  return installVerifiedFirmware(url, hash, size) ? Health::Installed : Health::InstallFailed;
}

// --- Sleep preparation: put peripherals to sleep and arm motion/charger wake sources ---
bool armMotionWake(int attempts) {
  if (!accelerometerReady) {
    if (accelerometerPresent) accelerometer.setMode(BMA400_MODE_LOW_POWER);
    return false;
  }
  // A hand still on the lid can trip the interrupt while arming. Retry briefly,
  // re-taking the wake reference each time, before falling back to a re-arm timer.
  for (int attempt = 0; attempt < attempts; ++attempt) {
    if (attempt) {
      accelerometer.setMode(BMA400_MODE_NORMAL);
      delay(500);
    }
    bma400_wakeup_conf config{};
    config.wakeup_ref_update = BMA400_UPDATE_ONE_TIME;
    config.sample_count = BMA400_SAMPLE_COUNT_2;
    config.wakeup_axes_en = BMA400_AXIS_XYZ_EN;
    config.int_wkup_threshold = 6;
    config.int_chan = BMA400_INT_CHANNEL_1;
    bool ok = accelerometer.setWakeupInterrupt(&config) == BMA400_OK;
    ok = (accelerometer.setInterruptPinMode(BMA400_INT_CHANNEL_1, BMA400_INT_PUSH_PULL_ACTIVE_1) == BMA400_OK) && ok;
    uint16_t status = 0;
    accelerometer.getInterruptStatus(&status);
    ok = (accelerometer.enableInterrupt(BMA400_AUTO_WAKEUP_EN, true) == BMA400_OK) && ok;
    ok = (accelerometer.setMode(BMA400_MODE_LOW_POWER) == BMA400_OK) && ok;
    delay(100); // Allow the 25 Hz low-power reference to settle.
    if (!ok) return false; // Configuration failure: retrying the same writes won't help.
    // Level-sensitive wake must not be armed while the line is already high.
    if (digitalRead(kMotionPin) == LOW) return true;
  }
  return false;
}

// --- Lid watch: keep catching lid movement for the rest of the wake ---
// Armed once the lid check is done. armMotionWake() leaves the BMA400 in low-power
// mode with auto-wakeup, so a movement raises INT1 and switches it to normal mode.
// Time the motion interrupt was last armed with the lid still (0: not armed cleanly).
uint32_t lidQuietSinceMs = 0;

void rearmLidWatch() {
  // A lid still moving leaves INT1 high: serviceLidWatch() retries.
  lidQuietSinceMs = armMotionWake(1) ? max<uint32_t>(millis(), 1) : 0;
}

void startLidWatch() {
  if (!accelerometerReady) return;
  rearmLidWatch();
  lidWatchArmed = true;
}

bool lidMotionFired() {
  if (digitalRead(kMotionPin) == HIGH) return true;
  // INT1 may be a short pulse; auto-wakeup leaves the BMA400 in normal mode, so
  // check the mode too, at most every half second.
  static uint32_t lastModeCheck = 0;
  if (millis() - lastModeCheck < 500) return false;
  lastModeCheck = millis();
  uint8_t mode = 0;
  return accelerometer.getMode(&mode) == BMA400_OK && mode == BMA400_MODE_NORMAL;
}

// Called while waiting (e-ink BUSY) and before deep sleep. On motion, sample the lid
// for a moment so readAcceleration() records a closed-to-tilted opening, accept a
// level lid as closed again, then re-arm for the next movement.
void serviceLidWatch() {
  if (!lidWatchArmed) return;
  if (!lidMotionFired()) {
    // No motion since the interrupt was armed with the lid still. If an opening is
    // still open on record and the lid now reads level, it was closed (for example
    // before the watch started): confirm it, so the next opening is recorded.
    if (retained.lidEvents.openingActive && lidQuietSinceMs &&
        millis() - lidQuietSinceMs >= kLidConfig.stableMs && readAcceleration() &&
        relod::horizontal(acceleration, kLidConfig)) {
      retained.lidEvents.confirmClosed();
      if (lidWatchStats.closes < 255) ++lidWatchStats.closes;
    }
    return;
  }
  lidMotionDuringWake = true;
  if (lidWatchStats.motions < 255) ++lidWatchStats.motions;
  const bool hadOpened = retained.haveOpened;
  const uint64_t openedBefore = retained.lastOpenedMs;
  // Same rule as the wake-time lid check: a closed lid re-arms opening detection
  // only after it has stayed level and still (LidGate), not on one flat sample.
  relod::LidGate gate(kLidConfig);
  bool closed = false;
  const uint32_t started = millis();
  // Sample until the movement settles: the lid is back level and still (the gate
  // needs 750 ms), or an opening was recorded. Stopping at a fixed 1.5 s missed
  // closes that took longer to settle, which left the next opening unrecorded.
  bool opened = false;
  do {
    const bool ok = readAcceleration();
    closed = gate.observe(acceleration, millis(), ok);
    opened = retained.haveOpened && (!hadOpened || retained.lastOpenedMs != openedBefore);
    if (closed || opened) break;
    delay(50);
  } while (millis() - started < kLidWatchSampleMs);
  if (opened) {
    lidOpenedDuringWake = true;
    if (lidWatchStats.openings < 255) ++lidWatchStats.openings;
  }
  if (closed) {
    retained.lidEvents.confirmClosed();
    if (lidWatchStats.closes < 255) ++lidWatchStats.closes;
  }
  Serial.printf("Lid watch: motion, opened=%s, closed=%s\n", lidOpenedDuringWake ? "yes" : "no",
      closed ? "yes" : "no");
  rearmLidWatch();
}

// Before deep sleep: an opening seen during this wake, or a lid still tilted after
// motion, gets the short lid follow-up so the new state is measured and shown.
bool lidNeedsFollowup() {
  if (!lidWatchArmed) return false;
  serviceLidWatch();
  const bool tilted = readAcceleration() && !relod::horizontal(acceleration, kLidConfig);
  if (lidOpenedDuringWake) persistOpenedTime();
  return lidOpenedDuringWake || (lidMotionDuringWake && tilted);
}

// EXT1 supports a separate wake level for each pin: watch for the opposite level.
// Ignore intermediate voltages, especially the measured 1.047 V green-on signal.
bool armChargerPin(int pin, uint32_t mv) {
  const int level = relod::chargerWakeLevel(mv);
  if (level < 0) return false;
  pinMode(pin, INPUT); // No pull-up into the USB-powered LED/status circuitry.
  if (digitalRead(pin) == level) return false; // Changed since ADC sample: retry by timer.
  return esp_sleep_enable_ext1_wakeup_io(1ULL << pin,
      level ? ESP_EXT1_WAKEUP_ANY_HIGH : ESP_EXT1_WAKEUP_ANY_LOW) == ESP_OK;
}

// Charger-only wakes pass an absolute deadline so display work cannot restart the
// report or lid-retry countdown. Fault/noise retries may wake sooner, never later.
void enterSleep(uint64_t sleepMs, bool allowMotion, uint64_t deadlineMs = 0) {
  const uint64_t deadline = deadlineMs ? deadlineMs : monotonicMs() + sleepMs;
  sleepImager();
  stopWiFi();
  lidWatchArmed = false;
  const bool motionReady = armMotionWake(allowMotion ? 3 : 1);
  BatteryDisplay::disableGpioWake(); // Only EXT1 and the timer may wake deep sleep.
  esp_sleep_disable_ext1_wakeup_io(0);
  bool motionArmed = false;
  if (allowMotion && motionReady) {
    motionArmed = esp_sleep_enable_ext1_wakeup_io(1ULL << kMotionPin, ESP_EXT1_WAKEUP_ANY_HIGH) == ESP_OK;
  }
  if (allowMotion) wakeHealth.set(Subsystem::Motion, motionArmed ? Health::Ok : Health::WakeFailed);
  // Motion wake could not be armed: plan an early timer wake to try again rather than
  // sleeping until the next scheduled report without lid detection.
  const bool motionRearm = allowMotion && !motionArmed;
  if (motionRearm) {
    if (retained.motionArmFailures < 255) ++retained.motionArmFailures;
  } else if (allowMotion) {
    retained.motionArmFailures = 0;
  }
  readCharger(); // Catch a plug/unplug that happened during the e-ink refresh.
  wakeHealth.set(Subsystem::Charger,
      charger.state == relod::ChargerState::Unknown ? Health::Unclassified : Health::Ok);
  const uint64_t now = monotonicMs();
  if (now - retained.chargerWakeWindowMs >= 10000) {
    retained.chargerWakeWindowMs = now;
    retained.chargerWakeCount = 0;
  }
  const bool backoff = retained.chargerWakeCount >= 4;
  const bool yellowArmed = !backoff && armChargerPin(kChargerYellowPin, charger.yellowMv);
  const bool greenArmed = !backoff && armChargerPin(kChargerGreenPin, charger.greenMv);
  const bool expectedYellow = relod::chargerWakeLevel(charger.yellowMv) >= 0;
  const bool expectedGreen = relod::chargerWakeLevel(charger.greenMv) >= 0;
  // A charger reading that stays unclassified stops retrying after a few wakes instead
  // of waking every five minutes indefinitely.
  const bool unknownRetry = charger.state == relod::ChargerState::Unknown &&
      retained.chargerRetryCount < relod::kMaxChargerRetries;
  const bool retry = backoff || unknownRetry ||
      (expectedYellow && !yellowArmed) || (expectedGreen && !greenArmed);
  const bool missedRefresh = now >= retained.displayRetryMs &&
      charger.state != retained.displayedCharger;
  const uint64_t remaining = relod::sleepUntilMs(now, deadline);
  uint64_t timerMs = remaining;
  if (retry) {
    timerMs = min(timerMs, relod::chargerRetryMs(retained.chargerRetryCount));
    if (retained.chargerRetryCount < 255) ++retained.chargerRetryCount;
  } else {
    if (charger.state != relod::ChargerState::Unknown) retained.chargerRetryCount = 0;
    if (missedRefresh) timerMs = min(timerMs, uint64_t(1000));
  }
  if (motionRearm) timerMs = min(timerMs, relod::motionRearmMs(retained.motionArmFailures));
  retained.scheduledWakeMs = deadline; // Charger wakes cannot postpone report / lid-retry deadlines.
  retained.resumeMotion = allowMotion;
  // Any early timer wake (charger retry, missed refresh or motion re-arm) only refreshes
  // the header and re-arms wake sources, then resumes the same deadline.
  retained.chargerRetryWake = timerMs < remaining;
  esp_sleep_enable_timer_wakeup(timerMs * 1000ULL);
  logHealth();
  retained.lastAwakeMs = millis();
  lastRefreshMs = display.refreshMs;
  lastLightSleepMs = lightSleepMs;
  snprintf(lastRefreshWhy, sizeof(lastRefreshWhy), "%s", refreshWhy);
  lastLidWatchStats = lidWatchStats;
  Serial.printf("Charger: %s, yellow=%lu mV, green=%lu mV, wake=%s\n",
      chargerStateText(charger.state), static_cast<unsigned long>(charger.yellowMv),
      static_cast<unsigned long>(charger.greenMv), yellowArmed || greenArmed ? "on" : "off");
  Serial.printf("Sleep %lu s, motion=%s, pending=%u, awake=%lu ms\n",
                static_cast<unsigned long>(timerMs / 1000), motionArmed ? "on" : "off",
                retained.pending.count, static_cast<unsigned long>(retained.lastAwakeMs));
  Serial.flush();
  esp_deep_sleep_start();
}

// --- Main wake cycle: restore state, choose work, then return to deep sleep ---
void setup() {
  // 1. Restore retained state and initialize the interfaces needed on this wake.
  Serial.begin(115200);
  if (RELOD_DEBUG) delay(1500);
  coldBoot = esp_reset_reason() != ESP_RST_DEEPSLEEP;
#ifdef RELOD_TRACA_HOST
  if (coldBoot) tracaProvisionWindow();
#endif
  const uint64_t now = monotonicMs();
  if (coldBoot || retained.magic != kRtcMagic) {
    retained = Retained{};
    loadDisplayPreferences();
    retained.magic = kRtcMagic;
    retained.session = esp_random();
    retained.reportDueMs = now;
  }
  setenv("TZ", kTimeZone, 1);
  tzset();
  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_WIFI_STA); // No radio startup needed for identity.
  char macText[18];
  snprintf(macText, sizeof(macText), "%02x:%02x:%02x:%02x:%02x:%02x", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  deviceId = macText;
  Serial.printf("Relod %s, wake=%d\n", kVersion, esp_sleep_get_wakeup_cause());
  Serial.println(relod::kReleaseIdentity);
  analogReadResolution(12);
  Wire.begin();
  Wire.setClock(400000);
  Wire.setTimeOut(50);
  // 2. Identify the wake source before reconfiguring the sensor or wake pins.
  const auto wakeCause = esp_sleep_get_wakeup_cause();
  const uint64_t wakePins = wakeCause == ESP_SLEEP_WAKEUP_EXT1 ? esp_sleep_get_ext1_wakeup_status() : 0;
  for (const int pin : {kMotionPin, kChargerYellowPin, kChargerGreenPin}) {
    rtc_gpio_deinit(static_cast<gpio_num_t>(pin));
  }
  pinMode(kMotionPin, INPUT_PULLDOWN);
  pinMode(kChargerYellowPin, INPUT);
  pinMode(kChargerGreenPin, INPUT);
  analogSetPinAttenuation(kChargerYellowPin, ADC_11db);
  analogSetPinAttenuation(kChargerGreenPin, ADC_11db);
  // Preserve an interrupt arriving just after a charger wake, before sensor reconfiguration.
  const bool motionPending = !coldBoot && retained.resumeMotion && digitalRead(kMotionPin) == HIGH;
  initAccelerometer();
  const bool motionWake = motionPending || (wakePins & (1ULL << kMotionPin)) ||
      wakeCause == ESP_SLEEP_WAKEUP_GPIO;
  const bool chargerWake = (wakePins & kChargerMask) ||
      (wakeCause == ESP_SLEEP_WAKEUP_TIMER && retained.chargerRetryWake);
  readCharger();
  if (chargerWake && retained.chargerWakeCount < 255) ++retained.chargerWakeCount;
  const uint64_t actionNow = monotonicMs(); // ADC/sensor startup may cross a report deadline.
  // 3a. Charger-only shortcut: update the header using the last measurement snapshot.
  if (relod::chargerRefreshOnly(coldBoot, chargerWake, motionWake, actionNow,
                               retained.reportDueMs, retained.scheduledWakeMs)) {
    // Preserve the previous measurement and network snapshot. No ToF, climate, POST, or OTA.
    readBattery();
    connectedForDisplay = retained.displayConnected;
    wifiAttemptedForDisplay = retained.displayWifiAttempted;
    ssidForDisplay = retained.displaySsid;
    const String previousState = retained.displayState[0] ? retained.displayState : "Waiting for lid check";
    renderDisplay(previousState);
    const uint64_t deadline = min(retained.scheduledWakeMs, retained.reportDueMs);
    enterSleep(1, retained.resumeMotion, deadline);
    return;
  }
  // 3b. During motion cooldown, remember an opening without starting another report.
  if (motionWake && actionNow < retained.nextMotionMs && actionNow < retained.reportDueMs) {
    // Retain an observed opening even when reporting is suppressed by cooldown.
    readAcceleration();
    persistOpenedTime();
    if (chargerWake) {
      readBattery();
      connectedForDisplay = retained.displayConnected;
      wifiAttemptedForDisplay = retained.displayWifiAttempted;
      ssidForDisplay = retained.displaySsid;
      const String previousState = retained.displayState[0] ? retained.displayState : "Waiting for lid check";
      renderDisplay(previousState);
    }
    Serial.printf("Lid cooldown: wake=%d, opened=%s\n", esp_sleep_get_wakeup_cause(), lastOpenedText().c_str());
    enterSleep(1, false, min(retained.nextMotionMs, retained.reportDueMs));
    return;
  }
  // 3c. Normal cycle: qualify the lid and take a distance sample only when stable.
  retained.nextMotionMs = actionNow + relod::kMotionCooldownMs; // Bound repeated motion even when the lid never qualifies.
  // Each new lid movement gets its own set of follow-ups, even if an earlier
  // long opening used them all up.
  if (motionWake) retained.lidRetries = 0;
  const bool scheduledReportDue = actionNow >= retained.reportDueMs;
  if (scheduledReportDue) {
    retained.reportDueMs = actionNow + relod::kReportIntervalMs;
    retained.lidRetries = 0;
  }
  relod::LidGate gate(kLidConfig);
  const bool horizontal = accelerometerReady && waitForStableLid(gate);
  Serial.printf("Lid acceleration: %.3f %.3f %.3f g; stable=%s\n", acceleration.x,
                acceleration.y, acceleration.z, horizontal ? "yes" : "no");
  Serial.printf("Lid event: wake=%d, opened=%s\n", esp_sleep_get_wakeup_cause(), lastOpenedText().c_str());
  // Printed here, not at boot: USB serial reconnects ~1.5 s after each wake.
  Serial.printf("Reset reason=%d; previous wake: awake=%lu ms, refresh=%lu ms, light-sleep=%lu ms, regions=%s, lid watch: motions=%u openings=%u closes=%u\n",
      static_cast<int>(esp_reset_reason()), static_cast<unsigned long>(retained.lastAwakeMs),
      static_cast<unsigned long>(lastRefreshMs), static_cast<unsigned long>(lastLightSleepMs),
      lastRefreshWhy[0] ? lastRefreshWhy : "none", lastLidWatchStats.motions,
      lastLidWatchStats.openings, lastLidWatchStats.closes);
  Sample sample{};
  const bool measured = horizontal && takeDistanceSample(sample);
  readClimate();
  readBattery();
  if (measured) {
    finishSample(sample);
    retained.lastGood = sample;
    retained.haveLastGood = true;
    retained.pending.push(sample);
    retained.pendingLid = false;
    retained.lidRetries = 0;
    retained.nextMotionMs = monotonicMs() + relod::kMotionCooldownMs;
  } else {
    // Cold hardware starts in high-power idle, and firmware may have been
    // replaced while the previous image was still ranging. Initialize once
    // solely to issue a reliable sleep command; never start a range here.
    if (coldBoot && !horizontal) {
      imagerAttempted = true;
      if (!beginImager()) wakeHealth.set(Subsystem::Tof, Health::InitFailed);
      sleepImager();
    }
    ++retained.skipped;
    retained.pendingLid = true;
  }
  // The lid check is done: watch for openings during Wi-Fi and the e-ink refresh.
  startLidWatch();
  const String stateText = measured ? "Lid ready - measured" :
      (!accelerometerReady ? "Check lid sensor" :
       (horizontal ? "Range unavailable" : "Hold lid level and still"));
  // 4. Send eligible measurements, then consider OTA within the remaining budget.
  bool updated = false;
  const bool otaDue = relod::otaOpportunity(monotonicMs(), retained.otaDueMs,
      coldBoot, scheduledReportDue, measured, batteryReady, batterySoc, batteryVoltage);
  if (otaDue) retained.otaDueMs = monotonicMs() + kDayMs;
  const bool useNetwork = measured || coldBoot || otaDue;
  // Show the new reading before Wi-Fi, which can take up to 30 s. Keep the last known
  // network line so the refresh after Wi-Fi is skipped when nothing else changed.
  // Cold boots keep the original order so the setup portal can take over the screen.
  if (useNetwork && !coldBoot) {
    connectedForDisplay = retained.displayConnected;
    wifiAttemptedForDisplay = retained.displayWifiAttempted;
    ssidForDisplay = retained.displaySsid;
    persistOpenedTime();
    renderDisplay(stateText);
    connectedForDisplay = false;
    wifiAttemptedForDisplay = false;
    ssidForDisplay = "Not connected";
  }
  // Cold boot still offers setup/recovery even with a tilted or absent lid.
  if (useNetwork) {
    if (connectWiFi()) {
      const uint32_t networkStarted = millis();
      syncClockIfDue();
      sendPending(networkStarted);
      // Join an existing Wi-Fi session on scheduled reports and cold boots only.
      if (coldBoot || scheduledReportDue) syncDisplayPreferences(networkStarted);
      // OTA is separate from the reporting budget and capped at 120 s streaming.
      if (otaDue) {
        const auto outcome = checkFirmware();
        wakeHealth.set(Subsystem::Ota, outcome);
        updated = outcome == Health::Installed;
      }
    }
  }
  // 5. Save the opening time, refresh the screen, and schedule the next wake.
  stopWiFi(); // Display refresh does not need the radio.
  persistOpenedTime(); // Record openings with a valid clock even when Wi-Fi is skipped.
  if (!useNetwork) {
    // No Wi-Fi this wake: keep showing the last known network state, so the header
    // icon does not flip and widen a band refresh to the whole screen.
    connectedForDisplay = retained.displayConnected;
    wifiAttemptedForDisplay = retained.displayWifiAttempted;
    ssidForDisplay = retained.displaySsid;
  }
  renderDisplay(stateText);
  if (updated) {
    // Sensors and display have already been put to sleep before rebooting.
    logHealth();
    Serial.flush();
    ESP.restart();
    return;
  }
  // A lid opened during this wake (after its lid check) gets the short follow-up,
  // like an opening that woke the board.
  if (lidNeedsFollowup()) {
    if (lidOpenedDuringWake) retained.lidRetries = 0;
    retained.pendingLid = true;
  }
  const uint64_t sleepMs = relod::nextSleepMs(monotonicMs(), retained.reportDueMs,
                                             retained.pendingLid, retained.lidRetries);
  const bool shortFollowup = retained.pendingLid && sleepMs <= relod::kLidRetryMs;
  enterSleep(sleepMs, !shortFollowup);
}

void loop() { delay(1000); } // setup ends in deep sleep or a verified OTA reboot.
