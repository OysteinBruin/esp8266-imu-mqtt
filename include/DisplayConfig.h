#ifndef DISPLAY_CONFIG_H
#define DISPLAY_CONFIG_H

#include <Arduino.h>

// SH1106 128x64 OLED (7-pin SPI module) on the ESP8266's hardware SPI (HSPI).

constexpr uint8_t OLED_CS = D8;   // GPIO15
constexpr uint8_t OLED_DC = D3;   // GPIO0
constexpr uint8_t OLED_RES = D0;  // GPIO16

constexpr uint32_t OLED_SPI_CLOCK_HZ = 8000000;  // one full frame ~1.2 ms
constexpr uint32_t DISPLAY_INTERVAL_MS = 200;    // 5 Hz

#endif  // DISPLAY_CONFIG_H
