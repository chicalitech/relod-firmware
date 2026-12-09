#pragma once

#include <cstddef>
#include <cstdint>

namespace relod {

enum class Subsystem : uint8_t {
  Lid, Motion, Tof, TofPower, Climate, Gauge, Charger, Epd, Wifi, Clock, Ota, Count,
};

constexpr auto kSubsystemCount = static_cast<std::size_t>(Subsystem::Count);
constexpr const char* kSubsystemNames[] = {
    "lid", "motion", "tof", "tof_power", "climate", "gauge",
    "charger", "epd", "wifi", "clock", "ota",
};
static_assert(sizeof(kSubsystemNames) / sizeof(kSubsystemNames[0]) == kSubsystemCount,
              "Each subsystem needs a serial label");

enum class Health : uint8_t {
  Unchecked, Ok, InitFailed, ConfigFailed, WakeFailed, ReadFailed, InvalidRead,
  LidUnstable, StartFailed, FrameTimeout, TooFewZones, StopFailed, SleepFailed,
  BusyCleared, NoBusySeen, BusyTimeout, Unclassified, ConnectFailed, SyncFailed,
  ClockInvalid, MetadataFailed, MetadataInvalid, NoUpdate, Installed, InstallFailed,
};

inline const char* healthText(Health status) {
  switch (status) {
    case Health::Unchecked: return "unchecked";
    case Health::Ok: return "ok";
    case Health::InitFailed: return "init_failed";
    case Health::ConfigFailed: return "config_failed";
    case Health::WakeFailed: return "wake_failed";
    case Health::ReadFailed: return "read_failed";
    case Health::InvalidRead: return "invalid_read";
    case Health::LidUnstable: return "lid_unstable";
    case Health::StartFailed: return "start_failed";
    case Health::FrameTimeout: return "frame_timeout";
    case Health::TooFewZones: return "too_few_zones";
    case Health::StopFailed: return "stop_failed";
    case Health::SleepFailed: return "sleep_failed";
    case Health::BusyCleared: return "busy_cleared";
    case Health::NoBusySeen: return "no_busy_seen";
    case Health::BusyTimeout: return "busy_timeout";
    case Health::Unclassified: return "unclassified";
    case Health::ConnectFailed: return "connect_failed";
    case Health::SyncFailed: return "sync_failed";
    case Health::ClockInvalid: return "clock_invalid";
    case Health::MetadataFailed: return "metadata_failed";
    case Health::MetadataInvalid: return "metadata_invalid";
    case Health::NoUpdate: return "no_update";
    case Health::Installed: return "installed";
    case Health::InstallFailed: return "install_failed";
  }
  return "unknown";
}

struct HealthSnapshot {
  Health values[kSubsystemCount];

  void set(Subsystem subsystem, Health value) {
    values[static_cast<std::size_t>(subsystem)] = value;
  }

  Health get(Subsystem subsystem) const {
    return values[static_cast<std::size_t>(subsystem)];
  }

  // Unchecked subsystems were deliberately skipped this wake. Keep their last result.
  bool merge(const HealthSnapshot& current) {
    bool changed = false;
    for (std::size_t i = 0; i < kSubsystemCount; ++i) {
      if (current.values[i] != Health::Unchecked && current.values[i] != values[i]) {
        values[i] = current.values[i];
        changed = true;
      }
    }
    return changed;
  }
};

} // namespace relod
