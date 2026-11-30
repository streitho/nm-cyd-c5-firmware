#pragma once

// NM-CYD-C5 (RockBase / NMTech ESP32-C5HR8 2.8" CYD) Hardware Pinout
// Shared SPI2 bus: ST7789 TFT + XPT2046 Resistive Touch (+ SD CS GPIO 10 unused)
#define PIN_SPI_SCK      6
#define PIN_SPI_MISO     2
#define PIN_SPI_MOSI     7

// ST7789 2.8" 320x240 Landscape TFT
#define PIN_LCD_CS       23
#define PIN_LCD_DC       24
#define PIN_LCD_BL       25   // Active HIGH
#define PIN_LCD_RST      -1   // Tied to chip RST

// XPT2046 Resistive Touch (shared SPI2, polled - no IRQ pin)
#define PIN_TOUCH_CS     1

// Onboard WS2812 RGB LED (GRB)
#define PIN_RGB_LED      27

// Onboard Mono Speaker Amplifier (LEDC PWM tone TX) & Optional Expansion Mic (ADC1 CH2)
#define PIN_AUDIO_OUT    26
#define PIN_MIC_ADC      3

// Display logical resolution (Landscape)
#define LCD_W            320
#define LCD_H            240
