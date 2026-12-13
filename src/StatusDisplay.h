#ifndef STATUS_DISPLAY_H
#define STATUS_DISPLAY_H

#include <U8g2lib.h>
#include "ImuReader.h"

struct DisplayState {
    bool wifiConnected = false;
    int8_t rssi = 0;  // dBm
    bool mqttConnected = false;
    bool imuReady = false;
    ImuFast fast;            // last fast read (valid == false if it failed)
    ImuStatus status;        // last status read (calibration)
    uint32_t published = 0;  // imu/fast messages accepted by publishJson(), since boot
    uint32_t dropped = 0;    // MqttPublisher::dropped()
};

// SH1106 128x64 status screen:
// WiFi RSSI / MQTT state, IMU state + calibration, heading/roll/pitch with a
// compass needle, and the publish rate. Faults are drawn inverted.
class StatusDisplay {
public:
    StatusDisplay();

    void begin();

    // Draws immediately. For blocking steps (IMU start, WiFi connect) while loop() is not running.
    void showConnecting(const char* ssid, uint8_t dots);

    // Redraws every DISPLAY_INTERVAL_MS.
    void loop(uint32_t now, const DisplayState& s);

private:
    void draw(const DisplayState& s);
    void drawInverted(int x, int y, const char* text);
    void drawCompass(int cx, int cy, int r, float headingDeg);
    void updateRate(uint32_t now, uint32_t published);

    U8G2_SH1106_128X64_NONAME_F_4W_HW_SPI u8g2_;
    uint32_t lastDraw_ = 0;
    uint32_t rateWindowStart_ = 0;
    uint32_t rateWindowCount_ = 0;
    uint16_t ratePerSec_ = 0;
};

#endif  // STATUS_DISPLAY_H
