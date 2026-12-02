#ifndef Pins_Arduino_h
#define Pins_Arduino_h

#include <stdint.h>

// ============================================================
// Board: XH-C5E (ESP32-C5-N16R8: 16MB Flash / 8MB PSRAM)
// Display: 2.8" ILI9341 TFT (240x320 SPI, No Touch)
// Controls: 3 Physical Buttons (Prev/Up, Select, Next/Down)
// Note: Do NOT use GPIO 15 (reserved for internal PSRAM CS)
// ============================================================

#define XH_C5E_TFT 1
#define ESP32C5_DEVKITC_1_TFT 1

// Serial / UART0
static const uint8_t TX = 11;
static const uint8_t RX = 12;

// I2C (Grove / PN532 / Sensors)
static const uint8_t SDA = 4;
static const uint8_t SCL = 5;
#define GROVE_SDA 4
#define GROVE_SCL 5

// Default SPI Bus (Shared with TFT)
static const uint8_t SS   = 10;
static const uint8_t MOSI = 7;
static const uint8_t MISO = 2;
static const uint8_t SCK  = 6;

// ============================================================
// Display Configuration: ILI9341 2.8" 240x320 (SPI)
// ============================================================
#define USER_SETUP_LOADED 1
#define ILI9341_DRIVER 1
#define TFT_WIDTH  240
#define TFT_HEIGHT 320

#define TFT_MOSI 7
#define TFT_MISO 2
#define TFT_SCLK 6
#define TFT_DC   8
#define TFT_CS   10
#define TFT_RST  -1   // Not connected
#define TFT_BL   25
#define TFT_BACKLIGHT_ON HIGH

#define SPI_FREQUENCY       20000000
#define SPI_READ_FREQUENCY  16000000

#define LOAD_GLCD   1
#define LOAD_FONT2  1
#define LOAD_FONT4  1
#define LOAD_FONT6  1
#define LOAD_FONT7  1
#define LOAD_FONT8  1
#define LOAD_GFXFF  1
#define SMOOTH_FONT 1

// ============================================================
// Touch Disabled
// ============================================================
#ifdef HAS_TOUCH
#undef HAS_TOUCH
#endif
#define TOUCH_CS -1

// ============================================================
// 3 Physical Buttons (Active LOW with INPUT_PULLUP)
// ============================================================
#define HAS_3_BUTTONS 1
#define BTN_ACT LOW

#define UP_BTN  0    // Prev / Up
#define SEL_BTN 28   // Select / OK
#define DW_BTN  1    // Next / Down

// ============================================================
// Onboard RGB LED (RGB@IO27)
// ============================================================
#define LED_PIN   27
#define RGB_LED   27

// ============================================================
// Extra / Optional Peripherals (Non-conflicting GPIOs)
// ============================================================
#define IR_RX_PIN 26
#define IR_TX_PIN 3

// Optional SPI Peripherals (CS=10 is used by TFT_CS, IO15 is PSRAM)
#define SDCARD_SCK  6
#define SDCARD_MISO 2
#define SDCARD_MOSI 7
#define SDCARD_CS   9

#define CC1101_CS   13
#define CC1101_GDO0 14
#define NRF24_CE    14
#define NRF24_CSN   13

#define SERIAL_TX 11
#define SERIAL_RX 12

#endif /* Pins_Arduino_h */
