# esp8266-imu-mqtt

ESP8266 firmware that reads orientation and motion from a **BNO055** 9-DOF IMU (on-chip
NDOF sensor fusion) and publishes the data as JSON to an **MQTT broker**. An SH1106
OLED shows connection, calibration and orientation status.

![Overview Image](docs/hardware-and-graphs.jpg)

```
BNO055 ──(I2C)──► ESP8266 ──(WiFi)──► MQTT broker ──► Any MQTT client
                     │
                     └──(SPI)──► SH1106 OLED (status)
```

## MQTT topics

Prefix `esp8266/imu` (change it in `include/ImuConfig.h`; it must be unique per device).

| Topic                | Rate      | Retained | Payload |
|----------------------|-----------|----------|---------|
| `esp8266/imu/fast`   | 25 Hz     | no       | `{"heading","roll","pitch"` (deg), `"gx","gy","gz"` (rad/s), `"ax","ay","az"` (linear accel, m/s², gravity removed), `"qw","qx","qy","qz"` (unit quaternion)`}` |
| `esp8266/imu/status` | 1 Hz      | yes      | `{"temp"` (°C), `"cal":{"sys","gyro","accel","mag"}` (0–3), `"mag":{"x","y","z"}` (µT, omitted if the read fails)`}` |
| `esp8266/imu/online` | on change | yes      | `online` on connect, `offline` when the connection is lost |

## Wiring (ESP-12E / NodeMCU)

| Device         | Signal  | ESP8266 pin  |
|----------------|---------|--------------|
| BNO055 (0x28)  | SDA     | D2 (GPIO4)   |
|                | SCL     | D1 (GPIO5)   |
| SH1106 OLED    | SCK     | D5 (GPIO14)  |
|                | MOSI    | D7 (GPIO13)  |
|                | CS      | D8 (GPIO15)  |
|                | DC      | D3 (GPIO0)   |
|                | RES     | D0 (GPIO16)  |

![Wiring Diagram](docs/wiring.png)

## Configuration

```bash
cp include/config.h.example include/config.h   # gitignored
```

| File                     | What                                   |
|--------------------------|----------------------------------------|
| `include/config.h`       | WiFi SSID/password, MQTT broker, client ID |
| `include/ImuConfig.h`    | IMU pins, publish rates, MQTT topics   |
| `include/DisplayConfig.h`| OLED pins, refresh rate                |

## Build and verify

1. Have an MQTT broker reachable at the address in `config.h`
   (e.g. [Mosquitto](https://mosquitto.org/) — `brew install mosquitto && brew services start mosquitto`;
   for LAN clients its config needs `listener 1883 0.0.0.0` and `allow_anonymous true`).
2. Build, upload and open the serial monitor (115200 baud) with PlatformIO:
   ```bash
   pio run -t upload && pio device monitor
   ```
3. Subscribe from another machine:
   ```bash
   mosquitto_sub -h <broker-ip> -t 'esp8266/imu/#' -v
   ```

## Project layout

```
esp8266-imu-mqtt/
├── platformio.ini          # board, libraries, build flags
├── include/
│   ├── config.h.example    # WiFi/MQTT template (copy to config.h)
│   ├── DisplayConfig.h     # OLED pins and refresh rate
│   └── ImuConfig.h         # IMU pins, rates, topics
└── src/
    ├── main.cpp            # setup/loop: WiFi, timers, publish
    ├── ImuReader.*         # BNO055 wrapper (init, retry, reads)
    ├── ImuPayload.h        # JSON payload formatting
    ├── MqttPublisher.*     # PubSubClient wrapper (reconnect, non-blocking publish)
    ├── StatusDisplay.*     # OLED status screen
    └── PeriodicTimer.h     # drift-free interval timer
```

## Dependencies

Declared in `platformio.ini` and fetched automatically: `knolleary/PubSubClient`,
`adafruit/Adafruit BNO055`, `adafruit/Adafruit Unified Sensor`, `olikraus/U8g2`.

## License

MIT - See [LICENSE](LICENSE).
