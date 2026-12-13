#ifndef IMU_CONFIG_H
#define IMU_CONFIG_H

#include <Arduino.h>

// BNO055 on I2C
constexpr uint8_t IMU_SDA_PIN = D2;  // GPIO4
constexpr uint8_t IMU_SCL_PIN = D1;  // GPIO5
constexpr uint8_t IMU_I2C_ADDRESS = 0x28;
constexpr uint32_t IMU_I2C_CLOCK_HZ = 100000;  // 100 kHz
constexpr uint32_t IMU_I2C_STRETCH_US = 2000;  // BNO055 stretches the clock; leave headroom

// Publish intervals
constexpr uint32_t IMU_FAST_INTERVAL_MS = 40;      // orientation + motion, one message -  25 Hz
constexpr uint32_t IMU_STATUS_INTERVAL_MS = 1000;  // calibration, temperature, mag - 1 Hz
constexpr uint32_t IMU_RETRY_INTERVAL_MS = 10000;  // retry begin() if the sensor was not found

// Consecutive failed reads before the sensor is treated as lost and re-initialised.
constexpr uint8_t IMU_MAX_READ_FAILS = 25;   // fast reads: 1 s at 25 Hz
constexpr uint8_t IMU_MAX_STATUS_FAILS = 2;  // status reads: 2 s at 1 Hz (allows fusion start-up)

// MQTT topics. Change the prefix to fit your topic tree. Retained messages make the
// prefix unique per device, like MQTT_CLIENT_ID.
#define IMU_TOPIC_PREFIX      "esp8266/imu"
#define MQTT_TOPIC_IMU_FAST   IMU_TOPIC_PREFIX "/fast"
#define MQTT_TOPIC_IMU_STATUS IMU_TOPIC_PREFIX "/status"
#define MQTT_TOPIC_IMU_ONLINE IMU_TOPIC_PREFIX "/online"  // retained; "offline" is the last will

constexpr const char* MQTT_ONLINE_MSG = "online";
constexpr const char* MQTT_OFFLINE_MSG = "offline";

#endif  // IMU_CONFIG_H
