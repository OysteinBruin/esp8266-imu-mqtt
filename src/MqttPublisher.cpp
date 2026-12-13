#include "MqttPublisher.h"

// MQTT PUBLISH overhead at QoS 0: fixed header (1) + remaining length (2, enough for
// payloads under 16 KB) + topic length (2).
static constexpr size_t MQTT_PUBLISH_OVERHEAD = 5;

// Last will QoS. PubSubClient only publishes at QoS 0, so keep the will consistent.
static constexpr uint8_t WILL_QOS = 0;

MqttPublisher::MqttPublisher(const char* broker, uint16_t port, const char* clientId,
                             const char* availabilityTopic, const char* onlineMsg,
                             const char* offlineMsg)
    : client_(wifiClient_), clientId_(clientId), availabilityTopic_(availabilityTopic),
      onlineMsg_(onlineMsg), offlineMsg_(offlineMsg) {
    // Also bounds blocking TCP writes, but publishJson() only writes when the send
    // buffer has room.
    wifiClient_.setTimeout(CONNECT_TIMEOUT_MS);
    client_.setSocketTimeout(SOCKET_TIMEOUT_S);
    client_.setBufferSize(BUFFER_SIZE);
    client_.setServer(broker, port);
}

bool MqttPublisher::ensureConnected() {
    if (client_.connected()) return true;

    const uint32_t now = millis();
    if (hasAttempted_ && (now - lastAttemptMs_) < RECONNECT_INTERVAL_MS) return false;
    hasAttempted_ = true;
    lastAttemptMs_ = now;

    Serial.print("MQTT connecting... ");
    if (client_.connect(clientId_, availabilityTopic_, WILL_QOS, true, offlineMsg_)) {
        Serial.println("ok");
        // Replaces the retained will message; the send buffer is empty right after connect.
        client_.publish(availabilityTopic_, onlineMsg_, true);
        return true;
    }
    Serial.printf("failed, rc=%d\n", client_.state());
    return false;
}

bool MqttPublisher::publishJson(const char* topic, const char* json, bool retained) {
    const size_t packetLen = MQTT_PUBLISH_OVERHEAD + strlen(topic) + strlen(json);
    if ((size_t)wifiClient_.availableForWrite() < packetLen) {
        ++dropped_;
        return false;
    }
    return client_.publish(topic, json, retained);
}

void MqttPublisher::loop() {
    client_.loop();
}
