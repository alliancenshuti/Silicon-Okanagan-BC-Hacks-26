// config.h -- pins and HMI settings for the ESP32 lift-cue unit. Edit for your wiring.
#pragma once
#define PIN_LED_STRIP     5      // WS2812/NeoPixel data (via 330 ohm resistor)
#define LED_COUNT         8      // steering-wheel LED bar length
#define LED_BRIGHTNESS    80     // 0-255 (sunlight: 160+)
#define PIN_BUZZER       18      // piezo buzzer (active-high, through a transistor for >20 mA)
#define PIN_STATUS_LED    2      // ESP32 DevKit onboard LED mirrors the cue
#define SERIAL_BAUD  115200      // telemetry link (USB or a CAN-to-UART bridge)
#define TELEMETRY_TIMEOUT_MS 500 // no packet for this long -> show "no data" and never cue
#define BEEP_MS 60               // short beep at each new lift cue
