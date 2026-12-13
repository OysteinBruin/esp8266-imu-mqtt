#include "StatusDisplay.h"
#include <math.h>
#include "DisplayConfig.h"

// Layout for the 128x64 screen with u8g2_font_6x10_tf. Text y values are baselines.
static constexpr int SCREEN_WIDTH = 128;
static constexpr int CHAR_WIDTH = 6;
static constexpr int CHARS_PER_LINE = SCREEN_WIDTH / CHAR_WIDTH;  // 21
static constexpr int FONT_ASCENT = 8;        // box above the baseline for inverted text
static constexpr int FONT_HEIGHT = 10;       // box height for inverted text
static constexpr int INVERT_PAD = 1;         // margin around inverted text
static constexpr size_t TEXT_BUF_SIZE = 32;  // one line plus space for snprintf

static constexpr int LINE_1 = 9;   // WiFi / MQTT
static constexpr int LINE_2 = 20;  // IMU state and calibration
static constexpr int RULE_Y = 23;  // horizontal rule under the status lines
static constexpr int LINE_HEADING = 34;
static constexpr int LINE_ROLL = 44;
static constexpr int LINE_PITCH = 54;
static constexpr int LINE_BOTTOM = 63;  // publish rate

static constexpr int CONNECT_SSID_Y = 24;
static constexpr int CONNECT_DOTS_Y = 40;

static constexpr int COMPASS_X = 108;
static constexpr int COMPASS_Y = 41;
static constexpr int COMPASS_R = 12;
static constexpr int COMPASS_HUB_R = 1;
static constexpr int COMPASS_TICK_GAP = 2;  // north tick distance above the dial

static constexpr uint32_t RATE_WINDOW_MS = 1000;
static constexpr uint32_t MS_PER_SECOND = 1000;

StatusDisplay::StatusDisplay() : u8g2_(U8G2_R0, OLED_CS, OLED_DC, OLED_RES) {}

void StatusDisplay::begin() {
    u8g2_.setBusClock(OLED_SPI_CLOCK_HZ);
    u8g2_.begin();
    u8g2_.setFont(u8g2_font_6x10_tf);
    u8g2_.setFontMode(1);  // transparent: text drawn in colour 0 clears pixels (inverted labels)
}

void StatusDisplay::showConnecting(const char* ssid, uint8_t dots) {
    char buf[TEXT_BUF_SIZE];
    u8g2_.clearBuffer();
    u8g2_.drawStr(0, LINE_1, "WiFi connecting");
    snprintf(buf, sizeof(buf), "%.*s", CHARS_PER_LINE, ssid);
    u8g2_.drawStr(0, CONNECT_SSID_Y, buf);
    // 0..CHARS_PER_LINE dots, then wrap around to an empty row.
    const uint8_t n = dots % (CHARS_PER_LINE + 1);
    for (uint8_t i = 0; i < n; ++i) u8g2_.drawStr(i * CHAR_WIDTH, CONNECT_DOTS_Y, ".");
    u8g2_.sendBuffer();
}

void StatusDisplay::loop(uint32_t now, const DisplayState& s) {
    updateRate(now, s.published);
    if (now - lastDraw_ < DISPLAY_INTERVAL_MS) return;
    lastDraw_ = now;
    draw(s);
}

void StatusDisplay::updateRate(uint32_t now, uint32_t published) {
    const uint32_t elapsed = now - rateWindowStart_;
    if (elapsed < RATE_WINDOW_MS) return;
    ratePerSec_ = (uint16_t)((published - rateWindowCount_) * MS_PER_SECOND / elapsed);
    rateWindowStart_ = now;
    rateWindowCount_ = published;
}

void StatusDisplay::drawInverted(int x, int y, const char* text) {
    const int w = u8g2_.getStrWidth(text);
    u8g2_.drawBox(x - INVERT_PAD, y - FONT_ASCENT, w + 2 * INVERT_PAD, FONT_HEIGHT);
    u8g2_.setDrawColor(0);
    u8g2_.drawStr(x, y, text);
    u8g2_.setDrawColor(1);
}

void StatusDisplay::drawCompass(int cx, int cy, int r, float headingDeg) {
    // BNO055 heading: 0 = north, increasing clockwise. Screen y grows downwards.
    const float a = headingDeg * DEG_TO_RAD;
    u8g2_.drawCircle(cx, cy, r);
    u8g2_.drawLine(cx, cy, cx + lroundf(r * sinf(a)), cy - lroundf(r * cosf(a)));
    u8g2_.drawDisc(cx, cy, COMPASS_HUB_R);
    u8g2_.drawPixel(cx, cy - r - COMPASS_TICK_GAP);  // fixed "north" tick above the dial
}

void StatusDisplay::draw(const DisplayState& s) {
    char buf[TEXT_BUF_SIZE];
    u8g2_.clearBuffer();

    // Line 1: WiFi left, MQTT right.
    if (s.wifiConnected) {
        snprintf(buf, sizeof(buf), "WiFi %d", s.rssi);
        u8g2_.drawStr(0, LINE_1, buf);
    } else {
        drawInverted(INVERT_PAD, LINE_1, "NO WIFI");
    }
    if (s.mqttConnected) {
        u8g2_.drawStr(SCREEN_WIDTH - u8g2_.getStrWidth("MQTT ok"), LINE_1, "MQTT ok");
    } else {
        drawInverted(SCREEN_WIDTH - INVERT_PAD - u8g2_.getStrWidth("NO MQTT"), LINE_1, "NO MQTT");
    }

    // Line 2: IMU state and calibration (sys gyro accel mag, 0..3).
    const bool imuData = s.imuReady && s.fast.valid;
    if (!s.imuReady) {
        drawInverted(INVERT_PAD, LINE_2, "IMU NOT FOUND");
    } else if (!s.fast.valid) {
        drawInverted(INVERT_PAD, LINE_2, "IMU READ FAIL");
    } else {
        snprintf(buf, sizeof(buf), "IMU ok  cal %u%u%u%u", s.status.calSys, s.status.calGyro,
                 s.status.calAccel, s.status.calMag);
        u8g2_.drawStr(0, LINE_2, buf);
    }
    u8g2_.drawHLine(0, RULE_Y, SCREEN_WIDTH);

    // Orientation block.
    if (imuData) {
        snprintf(buf, sizeof(buf), "Head %6.1f", s.fast.heading);
        u8g2_.drawStr(0, LINE_HEADING, buf);
        snprintf(buf, sizeof(buf), "Roll %6.1f", s.fast.roll);
        u8g2_.drawStr(0, LINE_ROLL, buf);
        snprintf(buf, sizeof(buf), "Ptch %6.1f", s.fast.pitch);
        u8g2_.drawStr(0, LINE_PITCH, buf);
        drawCompass(COMPASS_X, COMPASS_Y, COMPASS_R, s.fast.heading);
    } else {
        u8g2_.drawStr(0, LINE_HEADING, "Head    --");
        u8g2_.drawStr(0, LINE_ROLL, "Roll    --");
        u8g2_.drawStr(0, LINE_PITCH, "Ptch    --");
    }

    // Bottom line: publish rate. Inverted unless messages actually left in the last second.
    if (s.mqttConnected && ratePerSec_ > 0) {
        snprintf(buf, sizeof(buf), "pub %u/s drop %lu", ratePerSec_, (unsigned long)s.dropped);
        u8g2_.drawStr(0, LINE_BOTTOM, buf);
    } else {
        drawInverted(INVERT_PAD, LINE_BOTTOM, "NOT PUBLISHING");
    }

    u8g2_.sendBuffer();
}
