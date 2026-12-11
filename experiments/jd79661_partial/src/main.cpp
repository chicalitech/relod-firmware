// JD79661 partial-window experiment for the RELOD-6514 lid (2.13" 250x122 quad-color).
//
// The controller has a partial-window register (PTL, 0x83). Community notes say the
// panel's waveform has no fast mode, so a window refresh may take as long as a full
// one; this sketch measures it on the real panel.
//
// Sequence, logged with timings on serial (115200):
//   1. Full refresh of a test screen with a counter box.
//   2. Every 30 s: change only the counter and refresh just that window (PTL).
//   3. Every 5th update: full refresh instead, for comparison and to clear ghosting.
// Watch the panel: does only the box flash, and does the rest stay sharp?
#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_ThinkInk.h>
#include <Fonts/FreeSansBold18pt7b.h>
#include <Fonts/FreeSans9pt7b.h>

// Same wiring as relod_sparkfun_v8_0: SCK 19, MOSI 4, CS 5, DC 17, RST 16, BUSY 18.
constexpr int kBusyPin = 18;
constexpr uint32_t kBusyTimeoutMs = 60000;
// Counter box in screen (rotated, 250 x 122) coordinates.
constexpr int16_t kBoxX = 120, kBoxY = 40, kBoxW = 124, kBoxH = 44;

class PartialPanel : public ThinkInk_213_Quadcolor_AJHE5 {
 public:
  PartialPanel() : ThinkInk_213_Quadcolor_AJHE5(17, 16, 5, -1, kBusyPin, &SPI) {}
  uint32_t lastBusyMs = 0;
  bool lastTimedOut = false;

  // Refresh only the given screen rectangle. Returns the BUSY time of the refresh.
  uint32_t refreshWindow(int16_t rx, int16_t ry, int16_t rw, int16_t rh) {
    // Rotation 1 maps screen (x, y) to native (121 - y, x); the native buffer row is
    // 128 pixels (32 bytes, 2 bits per pixel). Sources snap to 4 pixels.
    int16_t x0 = constrain(121 - (ry + rh - 1), 0, 127) & ~3;
    int16_t x1 = constrain(121 - ry, 0, 127) | 3;
    int16_t y0 = constrain(rx, 0, 249);
    int16_t y1 = constrain(rx + rw - 1, 0, 249);
    Serial.printf("Window native x=%d..%d y=%d..%d\n", x0, x1, y0, y1);
    powerUp();  // hardware reset + init + power on
    const uint8_t ptl[] = {uint8_t(x0 >> 8), uint8_t(x0), uint8_t(x1 >> 8), uint8_t(x1),
                           uint8_t(y0 >> 8), uint8_t(y0), uint8_t(y1 >> 8), uint8_t(y1),
                           0x01};  // PMODE = 1: partial window on
    EPD_command(0x83, ptl, sizeof ptl);
    EPD_command(0x10, false);  // data start, window contents only
    dcHigh();
    for (int16_t y = y0; y <= y1; ++y) {
      for (int16_t b = x0 >> 2; b <= (x1 >> 2); ++b) SPItransfer(buffer1[b + y * 32]);
    }
    csHigh();
    update();
    powerDown();
    return lastBusyMs;
  }

  // Full refresh with partial mode explicitly off.
  uint32_t refreshFull() {
    display(true);  // powerUp() resets the controller, which also clears PMODE
    return lastBusyMs;
  }

 protected:
  void update() override {
    const uint8_t mode = 0x00;  // AC VCOM, as the Adafruit driver uses
    EPD_command(0x12, &mode, 1);
    const uint32_t started = millis();
    busy_wait();
    lastBusyMs = millis() - started;
  }
  void busy_wait() override {
    const uint32_t started = millis();
    lastTimedOut = false;
    while (digitalRead(kBusyPin) == LOW) {  // JD79661 BUSY is active low
      if (millis() - started >= kBusyTimeoutMs) { lastTimedOut = true; break; }
      delay(10);
    }
  }
};

PartialPanel display;
uint32_t counter = 0;

void drawCounter() {
  display.fillRect(kBoxX, kBoxY, kBoxW, kBoxH, EPD_YELLOW);
  display.drawRect(kBoxX, kBoxY, kBoxW, kBoxH, EPD_RED);
  display.setFont(&FreeSansBold18pt7b);
  display.setTextColor(EPD_BLACK);
  display.setCursor(kBoxX + 10, kBoxY + 34);
  display.printf("%03lu", static_cast<unsigned long>(counter));
}

void drawScreen() {
  display.clearBuffer();
  display.fillRect(0, 0, 250, 26, EPD_BLACK);
  display.setFont(&FreeSans9pt7b);
  display.setTextColor(EPD_WHITE);
  display.setCursor(6, 18);
  display.print("Partial refresh test");
  display.setTextColor(EPD_BLACK);
  display.setCursor(6, 56);
  display.print("Static text");
  display.setCursor(6, 76);
  display.print("should stay");
  display.setCursor(6, 112);
  display.print("Only the box should change");
  display.fillRect(6, 86, 20, 8, EPD_RED);
  display.fillRect(30, 86, 20, 8, EPD_YELLOW);
  drawCounter();
}

void report(const char* kind, uint32_t busyMs, uint32_t totalMs) {
  Serial.printf("%s refresh #%lu: busy=%lu ms, total=%lu ms%s\n", kind,
                static_cast<unsigned long>(counter), static_cast<unsigned long>(busyMs),
                static_cast<unsigned long>(totalMs), display.lastTimedOut ? " (BUSY TIMEOUT)" : "");
}

void setup() {
  Serial.begin(115200);
  delay(2000);
  Serial.println("JD79661 partial-window experiment");
  SPI.begin(19, -1, 4, 5);
  display.begin();
  display.setRotation(1);
  drawScreen();
  const uint32_t started = millis();
  const uint32_t busy = display.refreshFull();
  report("Full", busy, millis() - started);
}

void loop() {
  delay(30000);
  ++counter;
  const uint32_t started = millis();
  if (counter % 5 == 0) {
    drawScreen();
    const uint32_t busy = display.refreshFull();
    report("Full", busy, millis() - started);
  } else {
    drawCounter();
    const uint32_t busy = display.refreshWindow(kBoxX, kBoxY, kBoxW, kBoxH);
    report("Partial", busy, millis() - started);
  }
}
