#ifndef MQTT_PUBLISHER_H
#define MQTT_PUBLISHER_H

#include <ESP8266WiFi.h>
#include <PubSubClient.h>

class MqttPublisher {
public:
    MqttPublisher(const char* broker, uint16_t port, const char* clientId,
                  const char* availabilityTopic, const char* onlineMsg, const char* offlineMsg);

    bool ensureConnected();
    bool connected() { return client_.connected(); }

    // Publishes a pre-built JSON payload (not retained). Returns false without
    // blocking, and counts a drop, when the TCP send buffer has no room for it.
    bool publishJson(const char* topic, const char* json, bool retained = false);

    // Messages publishJson() dropped because the send buffer was full, since boot.
    uint32_t dropped() const { return dropped_; }

    void loop();

private:
    static constexpr uint32_t RECONNECT_INTERVAL_MS = 5000;
    static constexpr uint32_t CONNECT_TIMEOUT_MS = 1000;
    static constexpr uint16_t SOCKET_TIMEOUT_S = 2;
    // PubSubClient packet buffer: header, topic and payload must fit (default 256).
    static constexpr uint16_t BUFFER_SIZE = 320;

    WiFiClient wifiClient_;
    PubSubClient client_;
    const char* clientId_;
    const char* availabilityTopic_;
    const char* onlineMsg_;
    const char* offlineMsg_;
    uint32_t lastAttemptMs_ = 0;
    bool hasAttempted_ = false;
    uint32_t dropped_ = 0;
};

#endif  // MQTT_PUBLISHER_H
