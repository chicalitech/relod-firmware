#include "traca_upload.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <string>

using namespace relod::traca;

int main() {
  const std::string good = std::string(kTokenPrefix) + std::string(64, 'a');
  assert(validToken(good.c_str(), good.size()));
  std::string upper = good;
  upper.back() = 'A';
  assert(!validToken(upper.c_str(), upper.size()));
  assert(!validToken(good.c_str(), good.size() - 1));
  const std::string claim = "traca_claim_" + std::string(64, 'a');
  assert(!validToken(claim.c_str(), claim.size()));
  assert(!validToken(nullptr, 0));

  char id[64];
  assert(sampleId("d4:f9:8d:01:65:14", 0x0a1b2c3d, 17, id, sizeof(id)));
  assert(!std::strcmp(id, "d4f98d016514-0a1b2c3d-17"));
  assert(!sampleId("d4:f9:8d:01:65", 1, 1, id, sizeof(id)));
  assert(!sampleId("d4:f9:8d:01:65:1z", 1, 1, id, sizeof(id)));
  char tiny[8];
  assert(!sampleId("d4:f9:8d:01:65:14", 1, 1, tiny, sizeof(tiny)));

  char iso[32];
  assert(isoUtc(1797033600, iso, sizeof(iso)));
  assert(!std::strcmp(iso, "2026-12-12T00:00:00Z"));
  assert(!isoUtc(1000, iso, sizeof(iso)));

  const int64_t now = 1797033600;
  assert(sendable(now - 60, now));
  assert(!sendable(0, now));
  assert(!sendable(now - kMaxSampleAgeS - 1, now));
  assert(!sendable(now + 301, now));

  assert(!zoneUsable(0) && zoneUsable(1) && zoneUsable(3499) && !zoneUsable(4001));
  assert(inRange(21.5f, -40, 125) && !inRange(NAN, -40, 125) && !inRange(130, -40, 125));
  assert(clampPercent(102.3f) == 100 && clampPercent(-1) == 0 && clampPercent(55) == 55);

  assert(classifyReceipt("accepted") == Receipt::Stored);
  assert(classifyReceipt("duplicate") == Receipt::Stored);
  assert(classifyReceipt("rejected") == Receipt::Dropped);
  assert(classifyReceipt("conflict") == Receipt::Dropped);
  assert(classifyReceipt("pending") == Receipt::Unknown);
  assert(classifyReceipt(nullptr) == Receipt::Unknown);
  std::puts("traca upload helpers ok");
  return 0;
}
