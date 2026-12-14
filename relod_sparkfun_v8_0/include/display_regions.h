#pragma once

#include <cstdint>

// Region updates for the 2.13" quad-color JD79661 lid panel (250 x 122 on screen,
// rotation 1). The panel can refresh a window (PTL, 0x83), but its color waveform
// takes as long as a full refresh (~22-40 s), so windows only stop the rest of the
// screen from flashing; they do not save time. Bands span the full screen width.
namespace relod {

struct ScreenBand {
  int16_t top, bottom;  // inclusive screen rows
  constexpr bool empty() const { return bottom < top; }
};

// Screen rows owned by each part of the layout (see drawDisplayContent()).
constexpr ScreenBand kHeaderBand{0, 25};        // name, Wi-Fi and battery icons
constexpr ScreenBand kKitchenTempBand{27, 55};  // kitchen_dashboard temperature boxes
constexpr ScreenBand kInfoBand{75, 121};        // temp line, network, measured, opened, state

// After this many window refreshes, do a full one to clear the slight fading that
// window refreshes leave outside the window.
constexpr uint8_t kMaxPartialRefreshes = 9;

constexpr ScreenBand unionBand(ScreenBand a, ScreenBand b) {
  return a.empty() ? b : b.empty() ? a :
      ScreenBand{a.top < b.top ? a.top : b.top, a.bottom > b.bottom ? a.bottom : b.bottom};
}

// Content that frames the whole screen (name, coffee, layout, setup portal) changed,
// the panel state is unknown, or enough window refreshes have accumulated.
constexpr bool needsFullRefresh(bool coldBoot, bool portal, bool frameChanged,
                                uint8_t partialCount, bool panelSupportsWindows) {
  return !panelSupportsWindows || coldBoot || portal || frameChanged ||
         partialCount >= kMaxPartialRefreshes;
}

// Native controller window for a screen band under rotation 1: native x = 121 - row,
// on a 128-source-wide buffer; sources snap to 4 pixels. Native y spans all 250 gates.
struct NativeWindow { int16_t x0, x1, y0, y1; };
constexpr NativeWindow nativeWindow(ScreenBand band) {
  const int16_t top = band.top < 0 ? 0 : band.top;
  const int16_t bottom = band.bottom > 121 ? 121 : band.bottom;
  const int16_t x0 = static_cast<int16_t>((121 - bottom) & ~3);
  const int16_t x1raw = static_cast<int16_t>((121 - top) | 3);
  return {x0, static_cast<int16_t>(x1raw > 127 ? 127 : x1raw), 0, 249};
}

}  // namespace relod
