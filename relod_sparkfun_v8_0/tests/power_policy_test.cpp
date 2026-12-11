#include "display_preferences.h"
#include "power_policy.h"
#include "health.h"
#include "ota_policy.h"
#include "display_regions.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>
#include <type_traits>

static_assert(std::is_trivial<relod::Queue<int, 4>>::value, "Queue must survive RTC wake");

// Compile-time checks run even with the ESP32 cross-compiler: no device needed.
constexpr bool openingEventsPreserveBriefTilts() {
  relod::LidEvents events{};
  if (events.observe(true, true)) return false; // Booting tilted is not an opening.
  events.confirmClosed();
  if (events.observe(false, true)) return false; // Bad reads / non-gravity ignored.
  if (events.observe(true, false)) return false; // Flat is not an opening.
  if (!events.observe(true, true)) return false; // First observed tilt is retained.
  if (events.observe(true, false)) return false; // Briefly flat does not re-arm.
  if (events.observe(true, true)) return false; // One event while still open.
  auto afterSleep = events;
  if (afterSleep.observe(true, true)) return false; // RTC state survives follow-up.
  afterSleep.confirmClosed(); // Re-arm only after the stable-lid gate passes.
  return afterSleep.observe(true, true);
}
static_assert(std::is_trivial<relod::LidEvents>::value, "Opening state must survive RTC wake");
static_assert(openingEventsPreserveBriefTilts(), "Brief opening must survive later flat samples and timer follow-ups");

static_assert(relod::chargerState(0, 0) == relod::ChargerState::Unplugged);
static_assert(relod::chargerState(174, 3500) == relod::ChargerState::Charging);
static_assert(relod::chargerState(3500, 1047) == relod::ChargerState::Full);
static_assert(relod::chargerState(174, 3100) == relod::ChargerState::Charging); // ADC high may clip.
static_assert(relod::chargerState(3300, 3300) == relod::ChargerState::Unknown);
static_assert(relod::chargerState(1800, 1047) == relod::ChargerState::Unknown);
static_assert(relod::chargerWakeLevel(174) == 1);
static_assert(relod::chargerWakeLevel(3500) == 0);
static_assert(relod::chargerWakeLevel(1047) == -1); // Never depend on ambiguous digital LOW.
static_assert(relod::chargerRetryMs(0) == 10000);
static_assert(relod::chargerRetryMs(4) == 160000);
static_assert(relod::chargerRetryMs(5) == 300000);
static_assert(relod::chargerRetryMs(255) == 300000);
static_assert(relod::displayBackoffMs(0) == 60000);
static_assert(relod::displayBackoffMs(1) == 60000);
static_assert(relod::displayBackoffMs(2) == 300000);
static_assert(relod::displayBackoffMs(4) == 3600000);
static_assert(relod::displayBackoffMs(255) == 7200000); // Never the former 24 h lockout.
static_assert(relod::motionRearmMs(1) == 30000);
static_assert(relod::motionRearmMs(3) == 120000);
static_assert(relod::motionRearmMs(255) == 600000);
static_assert(relod::kLidRetryMs * relod::kMaxLidRetries >= 90000); // Open-lid window kept.
// Region updates: windows cover the band, snapped outward to 4 sources.
static_assert(relod::nativeWindow(relod::kInfoBand).x0 == 0);
static_assert(relod::nativeWindow(relod::kInfoBand).x1 == 47);   // 121-75 = 46 -> 47
static_assert(relod::nativeWindow(relod::kHeaderBand).x0 == 96); // 121-25 = 96
static_assert(relod::nativeWindow(relod::kHeaderBand).x1 == 123); // 121 -> 123
static_assert(relod::nativeWindow({-5, 200}).x0 == 0 && relod::nativeWindow({-5, 200}).x1 == 123);
static_assert(relod::unionBand({0, 25}, {75, 121}).top == 0 && relod::unionBand({0, 25}, {75, 121}).bottom == 121);
static_assert(relod::unionBand({1, 0}, {75, 121}).top == 75); // Empty band is ignored.
static_assert(relod::unionBand({1, 0}, {1, 0}).empty());
static_assert(relod::needsFullRefresh(true, false, false, 0, true));   // Cold boot.
static_assert(relod::needsFullRefresh(false, true, false, 0, true));   // Setup portal.
static_assert(relod::needsFullRefresh(false, false, true, 0, true));   // Name/coffee/layout.
static_assert(relod::needsFullRefresh(false, false, false, 9, true));  // Every 10th refresh.
static_assert(relod::needsFullRefresh(false, false, false, 0, false)); // Mono panel path.
static_assert(!relod::needsFullRefresh(false, false, false, 8, true));
static_assert(relod::sleepUntilMs(50, 100) == 50);
static_assert(relod::sleepUntilMs(100, 100) == 1);
static_assert(relod::sleepUntilMs(101, 100) == 1); // No unsigned underflow after slow refresh.
static_assert(relod::chargerRefreshOnly(false, true, false, 50, 100, 75));
static_assert(!relod::chargerRefreshOnly(false, true, true, 50, 100, 75)); // Motion still handled.
static_assert(!relod::chargerRefreshOnly(false, true, false, 75, 100, 75)); // Lid retry due.
static_assert(!relod::chargerRefreshOnly(false, true, false, 100, 100, 200)); // Report due.
static_assert(!relod::chargerRefreshOnly(true, true, false, 50, 100, 75)); // Cold-boot setup preserved.

int main() {
  // A broken lid sensor or queued failed POST must not prevent a scheduled OTA check.
  assert(relod::otaOpportunity(100, 100, false, true, false, true, 50, 3.9f));
  assert(relod::otaOpportunity(100, 100, true, false, false, true, 50, 3.9f));
  assert(relod::otaOpportunity(100, 100, false, false, true, true, 30, 3.65f));
  assert(!relod::otaOpportunity(100, 101, true, true, true, true, 50, 3.9f));
  assert(!relod::otaOpportunity(100, 100, false, false, false, true, 50, 3.9f));
  assert(!relod::otaOpportunity(100, 100, true, true, true, false, 50, 3.9f));
  assert(!relod::otaOpportunity(100, 100, true, true, true, true, NAN, 3.9f));
  assert(!relod::otaOpportunity(100, 100, true, true, true, true, 50, INFINITY));
  assert(!relod::otaOpportunity(100, 100, true, true, true, true, 29, 3.9f));
  assert(!relod::otaOpportunity(100, 100, true, true, true, true, 50, 3.64f));
  static_assert(std::is_trivial<relod::ClimateCache>::value, "Climate cache must survive RTC wake");
  relod::ClimateCache climate{};
  assert(!climate.valid);
  assert(!climate.update(NAN, 50, 100));
  assert(!climate.valid); // Missing first reading must not appear as zero.
  assert(climate.update(24.5f, 48, 200));
  assert(climate.valid && climate.capturedMs == 200);
  assert(!climate.update(25, NAN, 300));
  assert(!climate.update(INFINITY, 50, 300));
  assert(!climate.update(25, -1, 300));
  assert(!climate.update(25, 101, 300));
  assert(climate.temperature == 24.5f && climate.humidity == 48 && climate.capturedMs == 200);
  assert(climate.update(-5, 0, 400));
  assert(climate.update(30, 100, 500));
  assert(climate.temperature == 30 && climate.humidity == 100 && climate.capturedMs == 500);

  const relod::LidConfig config{{0, 0, 1}, 12, 0.035f, 750};
  assert(relod::horizontal({0, 0, 1}, config));
  assert(!relod::horizontal({0, 0, -1}, config)); // Upside-down lid is not closed.
  assert(!relod::horizontal({1, 0, 0}, config));
  assert(!relod::horizontal({0, 0, 0}, config)); // Free fall / missing data.
  assert(!relod::horizontal({NAN, 0, 1}, config));
  assert(!relod::horizontal({0, 0, INFINITY}, config));
  assert(!relod::horizontal({0, 0, 1.2f}, config)); // Acceleration is not gravity.
  assert(relod::horizontal({0.17f, 0, 0.985f}, config)); // About 10 degrees.
  assert(!relod::horizontal({0.26f, 0, 0.966f}, config)); // About 15 degrees.
  assert(relod::horizontal({1, 0, 0}, {{1, 0, 0}, 12, 0.035f, 750}));
  assert(!relod::horizontal({0, 0, 1}, {{0, 0, 0}, 12, 0.035f, 750}));

  relod::LidGate gate(config);
  for (uint32_t ms = 0; ms < 750; ms += 50) assert(!gate.observe({0, 0, 1}, ms));
  assert(gate.observe({0, 0, 1}, 750));
  assert(!gate.observe({0.1f, 0, 0.995f}, 800)); // Movement resets stability.
  for (uint32_t ms = 850; ms < 1550; ms += 50) assert(!gate.observe({0.1f, 0, 0.995f}, ms));
  assert(gate.observe({0.1f, 0, 0.995f}, 1550));
  assert(!gate.observe({0.1f, 0, 0.995f}, 1600, false)); // Read errors fail closed.
  for (uint32_t ms = 1700; ms < 2450; ms += 50) assert(!gate.observe({0.1f, 0, 0.995f}, ms));
  assert(gate.observe({0.1f, 0, 0.995f}, 2450));
  // A long gap in observations cannot prove the lid stayed still.
  assert(!gate.observe({0.1f, 0, 0.995f}, 3000));
  gate.reset();
  for (uint32_t elapsed = 0; elapsed < 750; elapsed += 50)
    assert(!gate.observe({0, 0, 1}, uint32_t(0xFFFFFF00U + elapsed)));
  assert(gate.observe({0, 0, 1}, uint32_t(0xFFFFFF00U + 750))); // millis wrap.
  gate.reset();
  for (uint32_t ms = 0; ms <= 1000; ms += 100)
    assert(!gate.observe({ms * 0.0001f, 0, 1}, ms)); // Slow cumulative movement.

  uint8_t retries = 0;
  for (int i = 0; i < 12; ++i) assert(relod::nextSleepMs(0, 10800000, true, retries) == 8000);
  assert(retries == 12);
  assert(relod::nextSleepMs(0, 10800000, true, retries) == 10800000);
  retries = 0;
  assert(relod::nextSleepMs(9000, 10000, true, retries) == 1000);
  assert(relod::nextSleepMs(0, 10000, false, retries) == 10000);

  int64_t unixSeconds = 0;
  assert(relod::parseHttpDate("Thu, 10 Dec 2026 06:40:21 GMT", unixSeconds));
  assert(unixSeconds == 1796884821LL);
  assert(relod::parseHttpDate("Thu, 29 Feb 2024 00:00:00 GMT", unixSeconds));
  assert(unixSeconds == 1709164800LL);
  assert(!relod::parseHttpDate("Thu, 10 Foo 2026 06:40:21 GMT", unixSeconds));
  assert(!relod::parseHttpDate("garbage", unixSeconds));
  assert(!relod::parseHttpDate(nullptr, unixSeconds));
  assert(!relod::parseHttpDate("Thu, 01 Jan 1970 00:00:00 GMT", unixSeconds)); // Implausible.
  assert(relod::successfulHttp(200) && relod::successfulHttp(204));
  assert(!relod::successfulHttp(301) && !relod::successfulHttp(500));
  assert(relod::retryableHttp(-1) && relod::retryableHttp(408));
  assert(relod::retryableHttp(429) && relod::retryableHttp(503));
  assert(!relod::retryableHttp(400) && !relod::retryableHttp(401));

  assert(relod::newerVersion("8.0.1", "8.0.0"));
  assert(relod::newerVersion("9", "8.0.0"));
  assert(!relod::newerVersion("8.0", "8.0.0"));
  assert(!relod::newerVersion("7.9.9", "8.0.0"));
  for (const char* malformed : {"9evil", "9.", "9..0", "9.0.0.1", "9.0.0-beta", "", "999999999999"}) {
    assert(!relod::newerVersion(malformed, "8.0.0"));
  }
  assert(relod::sha256Hex("0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef"));
  assert(!relod::sha256Hex("0123"));
  assert(!relod::sha256Hex("g123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef"));
  assert(!relod::sha256Hex("0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef0"));
  relod::Queue<int, 4> queue{};
  queue.pop();
  for (int i = 1; i <= 5; ++i) queue.push(i);
  assert(queue.count == 4 && queue.dropped == 1 && queue.items[0] == 2);
  queue.pop();
  assert(queue.count == 3 && queue.items[0] == 3);
  relod::HealthSnapshot lastHealth{}, disconnected{}, skipped{}, recovered{};
  disconnected.set(relod::Subsystem::Epd, relod::Health::NoBusySeen);
  disconnected.set(relod::Subsystem::Tof, relod::Health::InitFailed);
  assert(lastHealth.merge(disconnected)); // Emit the new faults.
  assert(!lastHealth.merge(disconnected)); // Identical faults don't trigger another log.
  assert(!lastHealth.merge(skipped));
  assert(lastHealth.get(relod::Subsystem::Epd) == relod::Health::NoBusySeen);
  recovered.set(relod::Subsystem::Epd, relod::Health::BusyCleared);
  assert(lastHealth.merge(recovered));
  assert(lastHealth.get(relod::Subsystem::Tof) == relod::Health::InitFailed);

  auto displayPreferences = relod::defaultDisplayPreferences();
  assert(displayPreferences.revision == 0 && !displayPreferences.showWifiName);
  assert(relod::readDisplayLayout("shelf_tag", displayPreferences.layout));
  assert(displayPreferences.layout == relod::DisplayLayout::ShelfTag);
  assert(!relod::readDisplayLayout("invented_layout", displayPreferences.layout));
  assert(displayPreferences.layout == relod::DisplayLayout::ShelfTag);
  assert(relod::copyDisplayText("Kitchen Coffee", 14, displayPreferences.name));
  assert(!relod::copyDisplayText("bad\rname", 8, displayPreferences.name));
  assert(!relod::copyDisplayText("bad\0name", 8, displayPreferences.name));
  assert(!relod::copyDisplayText("too-long", sizeof(displayPreferences.name), displayPreferences.name));
  assert(std::strcmp(displayPreferences.name, "Kitchen Coffee") == 0);
  assert(relod::copyDisplayText("", 0, displayPreferences.coffee));
  assert(displayPreferences.coffee[0] == '\0');
  assert(!relod::validDisplayCredential("short", 5));
  assert(!relod::validDisplayCredential("aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa\n", 32));
  assert(relod::validDisplayCredential("012345678901234567890123456789ab", 32));
  assert(relod::displayTemperature(0.0f, 'F') == 32.0f);
  assert(relod::displayTemperature(20.0f, 'F') == 68.0f);
  assert(relod::displayTemperature(-10.0f, 'C') == -10.0f);

  std::puts("PASS: lid, sleep, network, queue, health and display preferences");
}
