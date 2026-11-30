#include "CYD28_TouchscreenR.h"
#include "core/powerSave.h"
#include "core/utils.h"
#include "hal/bright/bright.h"
#include "hal/device.h"
#include "hal/inputs/buttons.h"
#include "hal/inputs/touch.h"
#include <interface.h>

#ifndef TOUCH_CS
#define TOUCH_CS 5
#endif

#ifdef HAS_3_BUTTONS
#define UP_BTN 0
#define SEL_BTN 28
#define DW_BTN 1
#endif

#ifdef HAS_3_BUTTONS
static DeviceButtons buttonsCfg() { return DeviceButtons{UP_BTN, DW_BTN, SEL_BTN}; }
#endif

#ifdef HAS_TOUCH
extern CYD28_TouchR touch; // defined by hal/inputs/touch.cpp
static DeviceTouch touchCfg() {
    DeviceTouch cfg;
    // rotation:        0      1      2      3
    const bool swapXY[4] = {true, false, true, false};
    const bool mirrorX[4] = {true, false, false, true};
    const bool mirrorY[4] = {false, false, true, true};
    for (int i = 0; i < 4; i++) {
        cfg.SwapXY[i] = swapXY[i];
        cfg.MirrorX[i] = mirrorX[i];
        cfg.MirrorY[i] = mirrorY[i];
    }
    return cfg;
}
#endif

/***************************************************************************************
** Function name: _setup_gpio()
** Location: main.cpp
** Description:   initial setup for the device with display priority
***************************************************************************************/
void _setup_gpio() {
    // Isolate I2C, RF, IR, GPS, BadUSB and SD card to avoid pin/SPI conflicts with display
    bruceConfigPins.i2c_bus = {GPIO_NUM_NC, GPIO_NUM_NC};
    bruceConfigPins.rfTx = GPIO_NUM_NC;
    bruceConfigPins.rfRx = GPIO_NUM_NC;
    bruceConfigPins.irTx = GPIO_NUM_NC;
    bruceConfigPins.irRx = GPIO_NUM_NC;
    bruceConfigPins.rotation = 1;
    bruceConfigPins.uart_bus = {(gpio_num_t)12, (gpio_num_t)11}; // rx, tx
    bruceConfigPins.gps_bus = {GPIO_NUM_NC, GPIO_NUM_NC};
    bruceConfigPins.badusb_bus = {GPIO_NUM_NC, GPIO_NUM_NC};

    bruceConfigPins.outer_bus = {GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC};
    bruceConfigPins.PN532_bus = {GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC};
    bruceConfigPins.CC1101_bus = {
        GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC
    };
    bruceConfigPins.NRF24_bus = {
        GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC
    };
    bruceConfigPins.SDCARD_bus = {
        GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC
    };
#if !defined(LITE_VERSION)
    bruceConfigPins.W5500_bus = {
        GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC
    };
#endif

    // Deselect TFT_CS (10) and TOUCH_CS (5) before driving SPI lines
    pinMode(TFT_CS, OUTPUT);
    digitalWrite(TFT_CS, HIGH);
#ifdef HAS_TOUCH
    pinMode(TOUCH_CS, OUTPUT);
    digitalWrite(TOUCH_CS, HIGH);
#endif

    // Configure TFT SPI and control pins + clean hardware reset pulse
    pinMode(TFT_MOSI, OUTPUT);
    digitalWrite(TFT_MOSI, HIGH);
    pinMode(TFT_SCLK, OUTPUT);
    digitalWrite(TFT_SCLK, LOW);
    pinMode(TFT_DC, OUTPUT);
    digitalWrite(TFT_DC, HIGH);

#ifdef TFT_RST
    pinMode(TFT_RST, OUTPUT);
    digitalWrite(TFT_RST, LOW);
    delay(20);
    digitalWrite(TFT_RST, HIGH);
    delay(120);
#endif

#ifdef HAS_3_BUTTONS
    hal_buttons_init(buttonsCfg(), 3);
#endif

#ifdef ILI9341_DRIVER
    bruceConfig.colorInverted = 0;
#endif
}

/***************************************************************************************
** Function name: _post_setup_gpio()
** Location: main.cpp
** Description:   second stage gpio setup
***************************************************************************************/
void _post_setup_gpio() {
    hal_bright_attach(TFT_BL);
    hal_bright_set(TFT_BL, 100);
#ifdef HAS_TOUCH
    hal_touch_init(touchCfg(), 0, true);
#endif
}

/*********************************************************************
** Function: setBrightness
** location: settings.cpp
** set brightness value
**********************************************************************/
void _setBrightness(uint8_t brightval) { hal_bright_set(TFT_BL, brightval); }

/*********************************************************************
** Function: InputHandler
** Handles the variables PrevPress, NextPress, SelPress, AnyKeyPress and EscPress
**********************************************************************/
void InputHandler(void) {
    static unsigned long tm = 0;
    if (millis() - tm < 200 && !LongPress) return;
#ifdef HAS_TOUCH
    checkPowerSaveTime();
    {
        BruceTouchPoint t;
        if (hal_touch_read(touchCfg(), t)) {
            tm = millis();
            if (!hal_touch_apply(t)) return;
        }
    }
#endif
#ifdef HAS_3_BUTTONS
    hal_buttons_poll_3(buttonsCfg());
#endif
}

/*********************************************************************
** Function: powerOff
** location: mykeyboard.cpp
** Turns off the device (or try to)
**********************************************************************/
void powerOff() {}

/*********************************************************************
** Function: checkReboot
** location: mykeyboard.cpp
** Btn logic to turnoff the device (name is odd btw)
**********************************************************************/
void checkReboot() {}
