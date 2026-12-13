#include <Arduino.h>
#include <ESP8266WiFi.h>
#include "config.h"
#include "ImuConfig.h"
#include "MqttPublisher.h"
#include "ImuReader.h"
#include "ImuPayload.h"
#include "StatusDisplay.h"
#include "PeriodicTimer.h"

static constexpr uint32_t SERIAL_BAUD = 115200;  // keep in sync with monitor_speed
static constexpr uint32_t SERIAL_SETTLE_MS = 100;
static constexpr uint32_t WIFI_POLL_INTERVAL_MS = 500;
static constexpr uint32_t PUBLISH_STALL_WARN_MS = 50;  // log publishes that block this long
// Both JSON payloads; oversized ones are skipped. Worst case today: imu/fast ~180 bytes.
static constexpr size_t PAYLOAD_BUF_SIZE = 256;

static MqttPublisher mqtt(MQTT_BROKER, MQTT_PORT, MQTT_CLIENT_ID, MQTT_TOPIC_IMU_ONLINE,
                          MQTT_ONLINE_MSG, MQTT_OFFLINE_MSG);
static ImuReader imuReader;
static StatusDisplay display;
static DisplayState displayState;

static PeriodicTimer imuFastTimer(IMU_FAST_INTERVAL_MS);
static PeriodicTimer imuStatusTimer(IMU_STATUS_INTERVAL_MS);

// Blocking first connect, at boot. Later drops are handled by the SDK's auto-reconnect.
static void connectWifi() {
    Serial.printf("WiFi connecting to %s\n", WIFI_SSID);
    WiFi.persistent(false);  // do not write the credentials to flash on every boot
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    // Modem sleep (the default) holds incoming frames, TCP ACKs included, until the next
    // DTIM beacon. At the fast publish rate the send buffer fills while waiting.
    WiFi.setSleepMode(WIFI_NONE_SLEEP);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    uint8_t dots = 0;
    while (WiFi.status() != WL_CONNECTED) {
        display.showConnecting(WIFI_SSID, ++dots);
        delay(WIFI_POLL_INTERVAL_MS);
    }
    Serial.printf("WiFi connected, IP: %s\n", WiFi.localIP().toString().c_str());
}

// Logs WiFi drops and reconnects. Returns whether WiFi is connected.
static bool checkWifi() {
    static bool wasConnected = true;  // setup() returns connected
    const bool connected = WiFi.status() == WL_CONNECTED;
    if (connected != wasConnected) {
        if (connected) {
            Serial.printf("WiFi reconnected, IP: %s\n", WiFi.localIP().toString().c_str());
        } else {
            Serial.println("WiFi lost, reconnecting in the background");
        }
        wasConnected = connected;
    }
    return connected;
}

void setup() {
    Serial.begin(SERIAL_BAUD);
    delay(SERIAL_SETTLE_MS);
    display.begin();  // before the BNO055 and WiFi, which both block for a while

    // Disable Nagle's algorithm, so small MQTT packets go out immediately instead of
    // waiting on the broker's delayed ACK.
    WiFiClient::setDefaultNoDelay(true);

    display.showConnecting("IMU starting...", 0);
    const bool imuFound = imuReader.begin();
    Serial.println(imuFound ? "IMU: BNO055 ready (NDOF)" : "IMU: BNO055 not found, will retry");

    connectWifi();
}

// Publishes a formatted payload if formatting succeeded and it fit in the buffer.
static bool publishPayload(const char* topic, const char* buf, size_t size, int len,
                           bool retained) {
    if (len <= 0 || (size_t)len >= size) return false;
    return mqtt.publishJson(topic, buf, retained);
}

static bool publishFast(const ImuFast& d) {
    if (!d.valid || !mqtt.connected()) return false;
    char buf[PAYLOAD_BUF_SIZE];
    const int len = formatFast(buf, sizeof(buf), d);

    const uint32_t t0 = millis();
    const bool sent = publishPayload(MQTT_TOPIC_IMU_FAST, buf, sizeof(buf), len, false);
    const uint32_t dt = millis() - t0;
    if (dt > PUBLISH_STALL_WARN_MS) Serial.printf("STALL in publish: %lu ms\n", (unsigned long)dt);
    return sent;
}

static bool publishStatus(const ImuStatus& s, const ImuMag& m) {
    if (!s.valid || !mqtt.connected()) return false;
    char buf[PAYLOAD_BUF_SIZE];
    const int len = formatStatus(buf, sizeof(buf), s, m);
    // Retained, so new subscribers get the current calibration at once.
    return publishPayload(MQTT_TOPIC_IMU_STATUS, buf, sizeof(buf), len, true);
}

void loop() {
    // Never blocks on WiFi: the IMU and the display keep running while it is down.
    const bool wifiConnected = checkWifi();
    if (wifiConnected) {
        mqtt.ensureConnected();
        mqtt.loop();
    }

    const uint32_t now = millis();

    imuReader.service(now);
    // ready() is checked before each read: a failing read can mark the sensor lost.
    if (imuReader.ready() && imuFastTimer.due(now)) {
        displayState.fast = imuReader.readFast(now);
        if (publishFast(displayState.fast)) ++displayState.published;
    }
    if (imuReader.ready() && imuStatusTimer.due(now)) {
        displayState.status = imuReader.readStatus(now);
        if (displayState.status.valid) publishStatus(displayState.status, imuReader.readMag());
    }

    displayState.wifiConnected = wifiConnected;
    displayState.rssi = wifiConnected ? WiFi.RSSI() : 0;
    displayState.mqttConnected = mqtt.connected();
    displayState.imuReady = imuReader.ready();
    displayState.dropped = mqtt.dropped();
    display.loop(millis(), displayState);
}
