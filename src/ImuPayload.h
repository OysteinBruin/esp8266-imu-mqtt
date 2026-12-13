#ifndef IMU_PAYLOAD_H
#define IMU_PAYLOAD_H

#include <stdio.h>
#include "ImuReader.h"

// JSON payload builders. Both return the full length:
// >= n when the buffer was too small, or a negative value on error.

inline int formatFast(char* buf, size_t n, const ImuFast& d) {
    return snprintf(buf, n,
                    "{\"heading\":%.2f,\"roll\":%.2f,\"pitch\":%.2f,"
                    "\"gx\":%.3f,\"gy\":%.3f,\"gz\":%.3f,"
                    "\"ax\":%.2f,\"ay\":%.2f,\"az\":%.2f,"
                    "\"qw\":%.4f,\"qx\":%.4f,\"qy\":%.4f,\"qz\":%.4f}",
                    d.heading, d.roll, d.pitch, d.gx, d.gy, d.gz, d.ax, d.ay, d.az, d.qw, d.qx,
                    d.qy, d.qz);
}

inline int formatStatus(char* buf, size_t n, const ImuStatus& s, const ImuMag& m) {
    int len =
        snprintf(buf, n, "{\"temp\":%d,\"cal\":{\"sys\":%u,\"gyro\":%u,\"accel\":%u,\"mag\":%u}",
                 (int)s.temperature, s.calSys, s.calGyro, s.calAccel, s.calMag);
    if (len < 0 || (size_t)len >= n) return len;
    if (m.valid) {
        const int more = snprintf(buf + len, n - len, ",\"mag\":{\"x\":%.2f,\"y\":%.2f,\"z\":%.2f}",
                                  m.x, m.y, m.z);
        if (more < 0) return more;
        len += more;
        if ((size_t)len >= n) return len;
    }
    return len + snprintf(buf + len, n - len, "}");
}

#endif  // IMU_PAYLOAD_H
