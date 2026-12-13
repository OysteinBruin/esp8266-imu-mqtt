#ifndef IMU_READER_H
#define IMU_READER_H

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_BNO055.h>
#include "ImuConfig.h"
#include "PeriodicTimer.h"

// Fusion output that is published at the fast rate, as one imu/fast message
// (all fields, quaternion included).
struct ImuFast {
    bool valid = false;
    float heading = 0, roll = 0, pitch = 0;  // degrees
    float gx = 0, gy = 0, gz = 0;            // rad/s
    float ax = 0, ay = 0, az = 0;            // linear acceleration (gravity removed), m/s^2
    float qw = 0, qx = 0, qy = 0, qz = 0;    // unit quaternion
};

struct ImuMag {
    bool valid = false;
    float x = 0, y = 0, z = 0;  // microtesla
};

struct ImuStatus {
    bool valid = false;
    int8_t temperature = 0;  // chip temperature, degC (1 degC resolution)
    uint8_t calSys = 0, calGyro = 0, calAccel = 0, calMag = 0;  // 0 = uncalibrated .. 3 = fully
};

class ImuReader {
public:
    ImuReader();

    // Starts the BNO055 in NDOF fusion mode. Blocks for up to about a second.
    // Returns false if the sensor does not answer; service() then keeps retrying.
    bool begin();

    // Call every loop. While the sensor is not ready, retries begin() every
    // IMU_RETRY_INTERVAL_MS.
    void service(uint32_t now);

    bool ready() const { return ready_; }

    // Read failures are counted. After too many in a row the sensor is marked lost:
    // ready() turns false and service() re-initialises it on its next call.
    ImuFast readFast(uint32_t now);
    ImuMag readMag();
    ImuStatus readStatus(uint32_t now);

private:
    bool init();
    void configureBus();
    void markLost(uint32_t now, const char* reason);
    ImuFast readFastValues();

    Adafruit_BNO055 bno_;
    PeriodicTimer retryTimer_{IMU_RETRY_INTERVAL_MS};
    bool ready_ = false;
    uint8_t failCount_ = 0;        // consecutive invalid readFast() results
    uint8_t statusFailCount_ = 0;  // consecutive readStatus() results without fusion running
};

#endif  // IMU_READER_H
