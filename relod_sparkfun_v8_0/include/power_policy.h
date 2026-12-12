#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>

namespace relod {
constexpr uint64_t kReportIntervalMs = 3ULL * 60 * 60 * 1000;
// Follow-ups while the lid is open: shorter spacing so a closed lid is measured
// sooner, with the same ~1.5 minute total window as the former 6 x 15 s.
constexpr uint64_t kLidRetryMs = 8000;
constexpr uint8_t kMaxLidRetries = 12;
// After a lid check, further motion wakes only record the opening until this passes.
constexpr uint64_t kMotionCooldownMs = 10000;

// E-ink BUSY timeouts back off 1 min, 5 min, 15 min, 1 h, then 2 h, instead of a
// fixed 24 h lockout. Any successful refresh resets the count.
constexpr uint64_t displayBackoffMs(uint8_t failures) {
  return failures <= 1 ? 60000ULL : failures == 2 ? 300000ULL :
         failures == 3 ? 900000ULL : failures == 4 ? 3600000ULL : 7200000ULL;
}

// The BMA400 INT line was still high when arming motion wake: wake again soon to
// re-arm instead of going without lid detection until the next scheduled report.
// A persistently asserted line backs off to 10 minutes to protect the battery.
constexpr uint64_t motionRearmMs(uint8_t failures) {
  return failures <= 1 ? 30000ULL : failures == 2 ? 60000ULL :
         failures == 3 ? 120000ULL : failures == 4 ? 300000ULL : 600000ULL;
}

// Calibrated to the measured MCP73833 LED-status signals on RELOD-6514.
enum class ChargerState : uint8_t { Unknown, Unplugged, Charging, Full };
constexpr ChargerState chargerState(uint32_t yellowMv, uint32_t greenMv) {
  if (yellowMv <= 350 && greenMv <= 350) return ChargerState::Unplugged;
  if (yellowMv <= 350 && greenMv >= 2600) return ChargerState::Charging;
  if (yellowMv >= 2600 && greenMv <= 1500) return ChargerState::Full;
  return ChargerState::Unknown; // Unmeasured, transitional, or fault combination.
}
// Wake on the opposite level, only for signals clearly at a digital rail.
// In particular, the measured 1047 mV green-on level is never a wake source.
constexpr int chargerWakeLevel(uint32_t mv) {
  return mv <= 600 ? 1 : (mv >= 2600 ? 0 : -1);
}
// Failed/ambiguous inputs get progressively less frequent checks (10 s to 5 min).
// A charger reading that stays unclassified stops the retry wakes after this many
// (about 10 minutes in total); a classified reading starts the count again.
constexpr uint8_t kMaxChargerRetries = 6;
constexpr uint64_t chargerRetryMs(uint8_t attempts) {
  return attempts >= 5 ? 300000ULL : (10000ULL << attempts);
}
constexpr uint64_t sleepUntilMs(uint64_t now, uint64_t deadline) {
  return deadline > now ? deadline - now : 1;
}
constexpr bool chargerRefreshOnly(bool cold, bool chargerEvent, bool motionEvent,
                                  uint64_t now, uint64_t reportDue, uint64_t scheduledWake) {
  return !cold && chargerEvent && !motionEvent && now < reportDue && now < scheduledWake;
}

// A coherent temperature/RH pair for the screen, independent of distance.
// Keep old valid values on sensor failure without advancing their timestamp.
struct ClimateCache {
  float temperature, humidity;
  uint64_t capturedMs;
  bool valid;
  bool update(float temp, float rh, uint64_t now) {
    if (!std::isfinite(temp) || !std::isfinite(rh) || rh < 0 || rh > 100) return false;
    temperature = temp;
    humidity = rh;
    capturedMs = now;
    valid = true;
    return true;
  }
};

struct Vector3 { float x, y, z; };
struct LidConfig {
  Vector3 closedGravity;
  float maxTiltDegrees;
  float maxMovementG;
  uint32_t stableMs;
  uint32_t maxSampleGapMs = 200;
};

inline bool horizontal(Vector3 value, const LidConfig& config) {
  const float magnitude = std::sqrt(value.x * value.x + value.y * value.y + value.z * value.z);
  const auto ref = config.closedGravity;
  const float refMagnitude = std::sqrt(ref.x * ref.x + ref.y * ref.y + ref.z * ref.z);
  if (!std::isfinite(magnitude) || !std::isfinite(refMagnitude) ||
      magnitude < 0.90f || magnitude > 1.10f || refMagnitude < 0.1f) return false;
  const float cosine = (value.x * ref.x + value.y * ref.y + value.z * ref.z) /
                       (magnitude * refMagnitude);
  return cosine >= std::cos(config.maxTiltDegrees * 0.01745329252f);
}

// Track an observed opening separately from range success and retry scheduling.
// Zero-initialized RTC state requires a confirmed closed position first.
struct LidEvents {
  bool closedSeen;
  bool openingActive;
  constexpr void confirmClosed() { closedSeen = true; openingActive = false; }
  constexpr bool observe(bool validGravity, bool tilted) {
    if (!validGravity || !tilted || !closedSeen || openingActive) return false;
    openingActive = true;
    return true;
  }
};

// Stability is relative to the start of the window, not just the last sample:
// a slowly tilting lid must not pass because each individual step was small.
class LidGate {
 public:
  explicit LidGate(LidConfig config) : config_(config) {}
  void reset() { tracking_ = false; ready_ = false; }
  bool observe(Vector3 value, uint32_t nowMs, bool readOk = true) {
    if (!readOk || !horizontal(value, config_)) { reset(); return false; }
    if (tracking_ && static_cast<uint32_t>(nowMs - lastObservation_) > config_.maxSampleGapMs) reset();
    lastObservation_ = nowMs;
    const float dx = value.x - anchor_.x, dy = value.y - anchor_.y, dz = value.z - anchor_.z;
    if (!tracking_ || dx * dx + dy * dy + dz * dz > config_.maxMovementG * config_.maxMovementG) {
      anchor_ = value;
      since_ = nowMs;
      tracking_ = true;
      ready_ = false;
      return false;
    }
    ready_ = static_cast<uint32_t>(nowMs - since_) >= config_.stableMs;
    return ready_;
  }
 private:
  LidConfig config_;
  Vector3 anchor_{};
  uint32_t since_ = 0;
  uint32_t lastObservation_ = 0;
  bool tracking_ = false;
  bool ready_ = false;
};

inline uint64_t nextSleepMs(uint64_t now, uint64_t reportDue, bool needsFollowup,
                            uint8_t& retries) {
  uint64_t remaining = reportDue > now ? reportDue - now : kReportIntervalMs;
  if (needsFollowup && retries < kMaxLidRetries) {
    ++retries;
    if (remaining > kLidRetryMs) remaining = kLidRetryMs;
  }
  return remaining < 1000 ? 1000 : remaining;
}

// Clock: give SNTP a few seconds after Wi-Fi connects; after a miss, retry on the
// next network wake at least this long afterwards instead of hours later.
constexpr uint32_t kClockSyncWaitMs = 5000;
constexpr uint64_t kClockRetryMs = 15ULL * 60 * 1000;

// Parse an RFC 7231 HTTP Date header ("Wed, 10 Dec 2026 06:40:21 GMT") to Unix
// seconds, as a fallback clock source when NTP does not answer.
inline bool parseHttpDate(const char* text, int64_t& unixSeconds) {
  if (!text) return false;
  static const char* const months[] = {"Jan", "Feb", "Mar", "Apr", "May", "Jun",
                                       "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"};
  int day = 0, year = 0, hour = 0, minute = 0, second = 0, month = -1;
  char name[4] = {0};
  if (std::sscanf(text, "%*3s, %2d %3s %4d %2d:%2d:%2d GMT", &day, name, &year,
                  &hour, &minute, &second) != 6) return false;
  for (int i = 0; i < 12; ++i) {
    if (std::strcmp(name, months[i]) == 0) month = i + 1;
  }
  if (month < 0 || day < 1 || day > 31 || year < 2024 || year > 2200 || hour > 23 ||
      minute > 59 || second > 60) return false;
  // Days from 1970-01-01 (Howard Hinnant's days_from_civil).
  const int y = year - (month <= 2);
  const int era = y / 400;
  const int yoe = y - era * 400;
  const int doy = (153 * (month + (month > 2 ? -3 : 9)) + 2) / 5 + day - 1;
  const int doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  const int64_t days = int64_t(era) * 146097 + doe - 719468;
  unixSeconds = days * 86400 + hour * 3600 + minute * 60 + second;
  return true;
}

inline bool retryableHttp(int code) {
  return code < 0 || code == 408 || code == 429 || (code >= 500 && code <= 599);
}
inline bool successfulHttp(int code) { return code >= 200 && code < 300; }

// Strict numeric versions, one to three components. Reject suffixes, empty
// components, overflow and trailing garbage instead of accidentally upgrading.
inline bool parseVersion(const char* text, uint32_t (&parts)[3]) {
  if (!text || !*text) return false;
  parts[0] = parts[1] = parts[2] = 0;
  for (size_t i = 0; i < 3; ++i) {
    if (*text < '0' || *text > '9') return false;
    while (*text >= '0' && *text <= '9') {
      const uint32_t digit = *text++ - '0';
      if (parts[i] > (std::numeric_limits<uint32_t>::max() - digit) / 10) return false;
      parts[i] = parts[i] * 10 + digit;
    }
    if (!*text) return true;
    if (*text++ != '.' || i == 2) return false;
  }
  return false;
}
inline bool newerVersion(const char* candidate, const char* current) {
  uint32_t a[3], b[3];
  if (!parseVersion(candidate, a) || !parseVersion(current, b)) return false;
  for (size_t i = 0; i < 3; ++i) {
    if (a[i] != b[i]) return a[i] > b[i];
  }
  return false;
}
inline bool sha256Hex(const char* digest) {
  if (!digest) return false;
  for (size_t i = 0; i < 64; ++i) {
    const char c = digest[i];
    if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F'))) return false;
  }
  return digest[64] == '\0';
}

template <typename T, size_t Capacity> struct Queue {
  // Keep this aggregate trivial: an RTC object must not run a constructor
  // that clears the queue on each deep-sleep boot. Callers value-initialize it.
  T items[Capacity];
  uint8_t count;
  uint32_t dropped;
  void pop() {
    if (!count) return;
    for (size_t i = 1; i < count; ++i) items[i - 1] = items[i];
    --count;
  }
  void push(const T& item) {
    if (count == Capacity) { pop(); ++dropped; }
    items[count++] = item;
  }
};
}  // namespace relod
