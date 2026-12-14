#pragma once
// Pure helpers for uploading relod v8 samples to TRACA's device observation API
// (POST /api/device/observations). Kept free of Arduino types so native tests run.
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>

namespace relod::traca {

// TRACA hardware profile registered for this assembly (traca migration 0015).
constexpr char kHardwareProfile[] = "relod-sparkfun-c6-v8";
constexpr char kTokenPrefix[] = "traca_device_";
constexpr size_t kTokenHexLength = 64;
constexpr size_t kTokenLength = sizeof(kTokenPrefix) - 1 + kTokenHexLength;
constexpr int64_t kEarliestUnix = 1704067200;  // 2024-01-01, same floor as validTime().
// TRACA rejects observations older than seven days.
constexpr int64_t kMaxSampleAgeS = 7LL * 24 * 60 * 60;

// Matches TRACA's server check: Bearer traca_device_[a-f0-9]{64}.
inline bool validToken(const char* token, size_t length) {
  if (!token || length != kTokenLength) return false;
  if (std::strncmp(token, kTokenPrefix, sizeof(kTokenPrefix) - 1) != 0) return false;
  for (size_t i = sizeof(kTokenPrefix) - 1; i < length; ++i) {
    const char c = token[i];
    if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
  }
  return true;
}

// Stable per-sample ID: <mac without colons>-<session hex>-<sequence>.
// TRACA requires [a-zA-Z0-9_-]{1,100}; reusing it on retry yields a duplicate receipt.
inline bool sampleId(const char* macWithColons, uint32_t session, uint32_t sequence, char* out,
                     size_t outSize) {
  char mac[13];
  size_t used = 0;
  for (const char* p = macWithColons; p && *p; ++p) {
    if (*p == ':') continue;
    const char c = *p;
    if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F'))) return false;
    if (used >= 12) return false;
    mac[used++] = c;
  }
  if (used != 12) return false;
  mac[used] = '\0';
  const int written = std::snprintf(out, outSize, "%s-%08lx-%lu", mac,
                                    static_cast<unsigned long>(session),
                                    static_cast<unsigned long>(sequence));
  return written > 0 && static_cast<size_t>(written) < outSize;
}

// UTC ISO-8601 with a Z suffix, as zod's z.iso.datetime() requires.
inline bool isoUtc(int64_t unixSeconds, char* out, size_t outSize) {
  if (unixSeconds < kEarliestUnix || outSize < 21) return false;
  const time_t t = static_cast<time_t>(unixSeconds);
  std::tm parts{};
  if (!gmtime_r(&t, &parts)) return false;
  return std::strftime(out, outSize, "%Y-%m-%dT%H:%M:%SZ", &parts) == 20;
}

// A sample can be sent once it has a frozen, plausible capture time that TRACA still accepts.
inline bool sendable(int64_t measuredUnix, int64_t nowUnix) {
  return measuredUnix >= kEarliestUnix && nowUnix >= measuredUnix - 300 &&
         nowUnix - measuredUnix <= kMaxSampleAgeS;
}

// Convert a relod zone (0 = unusable) to TRACA's nullable millimetres.
inline bool zoneUsable(int16_t mm) { return mm > 0 && mm <= 4000; }

// Optional numeric fields are null outside TRACA's declared ranges.
inline bool inRange(float value, float low, float high) {
  return std::isfinite(value) && value >= low && value <= high;
}
inline float clampPercent(float value) { return value < 0 ? 0 : (value > 100 ? 100 : value); }

enum class Receipt : uint8_t { Unknown, Stored, Dropped };
// accepted/duplicate are durable server receipts. rejected/conflict will never succeed
// on retry with the same identity, so the device drops them instead of blocking its queue.
inline Receipt classifyReceipt(const char* status) {
  if (!status) return Receipt::Unknown;
  if (!std::strcmp(status, "accepted") || !std::strcmp(status, "duplicate")) return Receipt::Stored;
  if (!std::strcmp(status, "rejected") || !std::strcmp(status, "conflict")) return Receipt::Dropped;
  return Receipt::Unknown;
}

}  // namespace relod::traca
