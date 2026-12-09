#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace relod {
enum class DisplayLayout : uint8_t { CoffeeLabel, KitchenDashboard, ShelfTag };

struct DisplayPreferences {
  uint32_t revision;
  DisplayLayout layout;
  char temperatureUnit;
  bool showWifiName;
  char name[37];
  char coffee[73];
};

constexpr DisplayPreferences defaultDisplayPreferences() {
  return {0, DisplayLayout::CoffeeLabel, 'C', false, "", "Tantalizing Turkish"};
}

inline bool readDisplayLayout(const char* value, DisplayLayout& layout) {
  if (!std::strcmp(value, "coffee_label")) layout = DisplayLayout::CoffeeLabel;
  else if (!std::strcmp(value, "kitchen_dashboard")) layout = DisplayLayout::KitchenDashboard;
  else if (!std::strcmp(value, "shelf_tag")) layout = DisplayLayout::ShelfTag;
  else return false;
  return true;
}

// These GFX fonts use a printable ASCII glyph set. Reject controls and embedded
// NULs before copying, and leave the caller's buffer untouched on invalid input.
template <std::size_t N>
bool copyDisplayText(const char* value, std::size_t size, char (&destination)[N]) {
  if (!value || size >= N) return false;
  for (std::size_t i = 0; i < size; ++i) {
    const auto c = static_cast<unsigned char>(value[i]);
    if (c < 32 || c > 126) return false;
  }
  std::memcpy(destination, value, size);
  destination[size] = '\0';
  return true;
}

inline bool validDisplayCredential(const char* value, std::size_t size) {
  if (!value || size < 32 || size > 96) return false;
  for (std::size_t i = 0; i < size; ++i) {
    const char c = value[i];
    if (!(('a' <= c && c <= 'z') || ('A' <= c && c <= 'Z') ||
          ('0' <= c && c <= '9') || c == '_' || c == '-')) return false;
  }
  return true;
}

constexpr float displayTemperature(float celsius, char unit) {
  return unit == 'F' ? celsius * 9.0f / 5.0f + 32.0f : celsius;
}
}  // namespace relod
