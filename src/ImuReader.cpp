#include "ImuReader.h"
#include <math.h>

// Adafruit Unified Sensor id, only used to tag sensor events (not used here).
static constexpr int32_t BNO_SENSOR_ID = -1;
static constexpr uint32_t BNO_SETTLE_MS = 10;  // pause after begin() before reconfiguring
// A valid unit quaternion has |w|+|x|+|y|+|z| >= 1; a failed I2C read returns all zeros.
static constexpr float QUAT_MIN_ABS_SUM = 0.5f;
// SYS_STATUS register value while NDOF fusion runs. A failed I2C read and a sensor that
// has reset (back in CONFIG mode, idle) both read as 0.
static constexpr uint8_t BNO_SYS_STATUS_FUSION_RUNNING = 5;

ImuReader::ImuReader() : bno_(BNO_SENSOR_ID, IMU_I2C_ADDRESS, &Wire) {}

void ImuReader::configureBus() {
    Wire.setClockStretchLimit(IMU_I2C_STRETCH_US);
    Wire.setClock(IMU_I2C_CLOCK_HZ);
}

bool ImuReader::begin() {
    ready_ = init();
    failCount_ = 0;
    statusFailCount_ = 0;
    // Count the retry interval from the end of this (blocking) attempt.
    if (!ready_) retryTimer_.restart(millis());
    return ready_;
}

void ImuReader::markLost(uint32_t now, const char* reason) {
    Serial.printf("IMU lost (%s), re-initialising\n", reason);
    ready_ = false;
    failCount_ = 0;
    statusFailCount_ = 0;
    retryTimer_.expire(now);  // first retry on the next service() call
}

void ImuReader::service(uint32_t now) {
    if (ready_ || !retryTimer_.due(now)) return;
    Serial.println("IMU not ready, retrying init");
    begin();
}

bool ImuReader::init() {
    Wire.begin(IMU_SDA_PIN, IMU_SCL_PIN);
    configureBus();

    // Default operation mode of begin() is NDOF (9-DOF absolute orientation fusion).
    if (!bno_.begin()) return false;

    // Adafruit_BusIO re-initialises Wire inside begin(), so apply the settings again.
    configureBus();

    delay(BNO_SETTLE_MS);
    bno_.setExtCrystalUse(true);  // the Adafruit breakout has an external 32 kHz crystal
    return true;
}

template <size_t N> static bool allFinite(const float (&v)[N]) {
    for (size_t i = 0; i < N; ++i) {
        if (!isfinite(v[i])) return false;
    }
    return true;
}

ImuFast ImuReader::readFast(uint32_t now) {
    const ImuFast r = readFastValues();
    if (r.valid) {
        failCount_ = 0;
    } else if (++failCount_ >= IMU_MAX_READ_FAILS) {
        markLost(now, "fast reads failing");
    }
    return r;
}

ImuFast ImuReader::readFastValues() {
    ImuFast r;

    // Quaternion first: it doubles as a cheap I2C link check, and skips the remaining
    // reads when the bus is down.
    const imu::Quaternion q = bno_.getQuat();
    r.qw = q.w();
    r.qx = q.x();
    r.qy = q.y();
    r.qz = q.z();
    if (fabsf(r.qw) + fabsf(r.qx) + fabsf(r.qy) + fabsf(r.qz) < QUAT_MIN_ABS_SUM) return r;

    // BNO055 Euler register order: heading, roll, pitch.
    const imu::Vector<3> e = bno_.getVector(Adafruit_BNO055::VECTOR_EULER);
    r.heading = e.x();
    r.roll = e.y();
    r.pitch = e.z();

    // getVector() returns the gyro in degrees/s; convert to rad/s.
    const imu::Vector<3> g = bno_.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE);
    r.gx = g.x() * DEG_TO_RAD;
    r.gy = g.y() * DEG_TO_RAD;
    r.gz = g.z() * DEG_TO_RAD;

    const imu::Vector<3> a = bno_.getVector(Adafruit_BNO055::VECTOR_LINEARACCEL);
    r.ax = a.x();
    r.ay = a.y();
    r.az = a.z();

    // NaN/Inf are not valid JSON, so never let them reach the formatter.
    const float all[] = {r.heading, r.roll, r.pitch, r.gx, r.gy, r.gz, r.ax,
                         r.ay,      r.az,   r.qw,    r.qx, r.qy, r.qz};
    r.valid = allFinite(all);
    return r;
}

ImuMag ImuReader::readMag() {
    ImuMag r;
    const imu::Vector<3> m = bno_.getVector(Adafruit_BNO055::VECTOR_MAGNETOMETER);
    r.x = m.x();
    r.y = m.y();
    r.z = m.z();

    const float all[] = {r.x, r.y, r.z};
    // An exactly-zero vector means the read failed (the real field is never 0 on all axes).
    r.valid = allFinite(all) && !(r.x == 0 && r.y == 0 && r.z == 0);
    return r;
}

ImuStatus ImuReader::readStatus(uint32_t now) {
    ImuStatus r;
    uint8_t sysStatus = 0;
    bno_.getSystemStatus(&sysStatus, nullptr, nullptr);
    if (sysStatus != BNO_SYS_STATUS_FUSION_RUNNING) {
        if (++statusFailCount_ >= IMU_MAX_STATUS_FAILS) markLost(now, "fusion not running");
        return r;
    }
    statusFailCount_ = 0;

    bno_.getCalibration(&r.calSys, &r.calGyro, &r.calAccel, &r.calMag);
    r.temperature = bno_.getTemp();
    r.valid = true;
    return r;
}
