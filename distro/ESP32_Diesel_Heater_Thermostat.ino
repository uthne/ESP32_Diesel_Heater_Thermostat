#include "LittleFS.h"
#include <RTClib.h>
#include <Preferences.h>
#include <sys/time.h>
#include <esp_sntp.h>
#include <time.h>
#include <stdlib.h>
#include <math.h>
#include <new>
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <AsyncTCP.h>
#include <WebSocketsServer.h>
#include <ArduinoJson.h>
#include <Adafruit_GFX.h>
//#include <Adafruit_SSD1306.h> //Use with SSD1306 displays
#include <Adafruit_SH110X.h> //Use with SH110x displays
#include <AlashAHT.h>
#include <RCSwitch.h>

#define DEBUG_ON 1
// 0 will remove all debug output from compiled code

#if DEBUG_ON == 1
#define debug(x) Serial.print(x)
#define debugf(x,y) Serial.printf(x,y)
#define debugf3(x,y,z) Serial.printf(x,y,z)
#define debugln(x) Serial.println(x)
#else
#define debug(x)
#define debugf(x,y)
#define debugf3(x,y,z)
#define debugln(x)
#endif


// =====================================================
// Program settings
// =====================================================

#define I2C_SDA 21
#define I2C_SCL 22

#define I2C_ADDRESS_SCREEN 0x3C // Same adress for SSD1306 and SH110X
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
#define WHITE SH110X_WHITE    //Use with SH110x displays
#define BLACK SH110X_BLACK    //Use with SH110x displays

#define BUTTON_REPEAT_DELAY 200
#define SHORT_PRESS_MS 3000       // minimum length of a long press on button 5
#define LOOP_WEB_DELAY_MS 5000
#define SETUP_TIMEOUT_MS 20000
#define LED_BLINK_MS 500
#define BOOST_STEP_MS 1000
#define REMOTE_PULSLENGTH 257
#define USE_PULSLENGTH false      // false: will not use protocol or pulslength with transmitter

#define MAX_TEMP 40
#define MAX_TEMP_F 104
#define MIN_TEMP 10
#define MIN_TEMP_F 50
#define MAX_SWING 16
#define MAX_SWING_F 28
#define MIN_SWING 2
#define MIN_SWING_F 3

#define HEATER_STEP 8;   // number of steps in heater setting
#define HEAT_SETTING 5;  // Default heater setting

#define START 0
#define STOP 1
#define UP 2
#define DOWN 3

const unsigned long QUARANTINE_TIMEOUT_MS = 30000UL;    // 300000 = 5 minutes
const unsigned long REPEAT_SIGNAL_MS      = 300000UL;   // repeat every [] ms, if selected in prefs
const unsigned long OLED_TIMEOUT_MS       = 300000UL;   // turn off screen after 2 minutes

// =====================================
// Input and input
// =====================================
/*
  Buttons arranged in pattern
          1
        3 5 4
          2

  Button 1	GPIO 32	internal pull-up // MaxValue (temperature) up 1 degree, max MaxTemp
  Button 2	GPIO 33	internal pull-up // MaxValue (temperature) down 1 degree, min MinTemp
  Button 3	GPIO 25	internal pull-up // SwingValue (temperature) up 1 degree, max MaxSwing
  Button 4	GPIO 26	internal pull-up // SwingValue (temperature) down 1 degree, min MinSwing
  Button 5	GPIO 27	internal pull-up // Menu button i.e long press start/stop + short press info 
  433 MHz transmitter  GPIO 17	OUTPUT
  433 MHz receiver     GPIO 16	INPUT // most receivers have 5 Volt data pin, and must be reduced with 10k/22k voltage divider
  LED	               GPIO 23	OUTPUT
*/
const int BUTTON_PINS_1 = 32;
const int BUTTON_PINS_2 = 33;
const int BUTTON_PINS_3 = 23;
const int BUTTON_PINS_4 = 26;
const int BUTTON_PINS_5 = 27;
const int RF_TX_PIN = 17;
const int RF_RX_PIN = 16;
const int ACTIVE_LIGHT_OUT   = 18;
const int HEATER_LIGHT_OUT   = 19;
/* Heater light errors on startup:
  Equal 500/500 ms on/off            = Screen fail
  Long on / short off (800/200 ms)   = Temperature sensor fail
  Short on / long off (200/800 ms)   = LittleFS filesystem fail
  Short on / short off (200/200 ms)  = Preference read fail
  Long on / long off (1s / 1s).      = Wifi/AP fail
*/

bool buttonState2     = HIGH;
bool buttonState3     = HIGH;
bool buttonState4     = HIGH;
bool buttonState5     = HIGH;
bool buttonState1     = HIGH;
bool lastbuttonState1 = HIGH;

bool was_sw_reset     = false;    // was software reset?
bool adjustHasChanged = false;    // if adjustments to temperature setting or scale (Celsius/Farenheit)

unsigned long pressedTime  = 0;   // button 5 long press
unsigned long releasedTime = 0;   // button 5 long press
unsigned long lastLedBlink = 0;
unsigned long lastBoostStep = 0;

String lastTimestamp = "0";       // last time of start / stop as string
String lastTempstamp = "0";       // temperature of last start / stop as string

// =====================================
// Variables for control and webSocet
// =====================================

int CurrValue = 215;            // Int 10 * temperature - init value;
int MaxValue = 26;              // Set max teperature - init value in Celsius
int SwingValue = 6;             // Set swing value 
int MaxTemp = MAX_TEMP;         // Max possible temp
int MinTemp = MIN_TEMP;         // Min possible temp
int MaxSwing = MAX_SWING;       // Max temperature swing
int MinSwing = MIN_SWING;       // Min temperature swing
int HeatSteps = HEATER_STEP;    // number of steps in heater setting
int HeatSet = HEAT_SETTING;     // Default heater setting
int CurrentHeat = HEAT_SETTING; // Current heater setting (not stored)
int SyncHeat = 0;               // 0 or 1 - Synchronize heater steps on startup?
int Fahrenheit = 0;             // 0 or 1 - use fahrenheit?
int CurrentScale = 0;           // 0 or 1 - Celsius or Fahrenheit, for conversion
int AutoStep = 0;               // 0 or 1 - Let thermostat run steps based on temperature?
int RepeatSignal = 0;           // 0 or 1 - use repeat radio signal periodically?
int KeyLock = 0;                // 0 or 1 - lock temperature and swing adjustment buttons?
int NoWifi = 0;                 // 0 or 1 – Not connect to wifi
int SyncClock = 1;              // 0 or 1 – Sync clock to NTP
int Active = 0;                 // 0 or 1 – is thermostat active?
int Heating = 0;                // 0 not heating, 1 starting, 2 heating, 3 stopping?
int Quarantine = 0;             // 0 or 1 – in quarantine from starting or shutting down?

unsigned long lastQuarantine = 0;
unsigned long lastSignal = 0;


// =====================================
// GRAPHICS FOR OLED
// =====================================
/*
    Generated using https://mischianti.org/images-to-byte-array-online-converter-cpp-arduino/ from image file
    with output setting 'Arduino code', 'Add size to array', 'Use Identifier' and 'Horisontal - 1 bit per pixel'
    // 'flame_42x57', 42x57px */
const unsigned char flame_42x57 [342] PROGMEM = {0x00, 0x00, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x30, 0x00, 0x00, 0x00, 0x00, 0x00, 0x70, 0x00, 0x00, 0x00, 0x00, 0x01, 0xf0, 0x00, 0x00, 0x00, 0x00, 0x03, 0xe0, 0x00, 0x00, 0x00, 0x00, 0x07, 0xe0, 0x00, 0x00, 0x00, 0x00, 0x0f, 0xe0, 0x00, 0x00, 0x00, 0x00, 0x0f, 0xe0, 0x00, 0x00, 0x00, 0x00, 0x1f, 0xe0, 0x00, 0x00, 0x00, 0x00, 0x3f, 0xf0, 0x00, 0x00, 0x00, 0x00, 0x3f, 0xf0, 0x00, 0x00, 0x00, 0x00, 0x3f, 0xf8, 0x00, 0x00, 0x00, 0x00, 0x3f, 0xfc, 0x00, 0x00, 0x00, 0x00, 0x3f, 0xfe, 0x00, 0x00, 0x00, 0x00, 0x7f, 0xff, 0x00, 0x00, 0x00, 0x00, 0x7f, 0xff, 0x80, 0x00, 0x00, 0x00, 0x7f, 0xff, 0xc0, 0x00, 0x00, 0x00, 0x7f, 0xff, 0xe0, 0x00, 0x00, 0x00, 0x7f, 0xff, 0xf0, 0x00, 0x00, 0x00, 0x7f, 0xff, 0xf0, 0x00, 0x00, 0x00, 0x3f, 0xff, 0xf8, 0x00, 0x00, 0x02, 0x3f, 0xff, 0xfc, 0x00, 0x00, 0x02, 0x3f, 0xff, 0xfe, 0x00, 0x00, 0x06, 0x3f, 0xff, 0xfe, 0x00, 0x00, 0x06, 0x3f, 0xff, 0xff, 0x08, 0x00, 0x0e, 0x3f, 0xff, 0xff, 0x0c, 0x00, 0x0f, 0x1f, 0xff, 0xff, 0x84, 0x00, 0x0f, 0x1f, 0xff, 0xff, 0x86, 0x00, 0x1f, 0x9f, 0xff, 0xff, 0xc6, 0x00, 0x1f, 0xdf, 0xff, 0xff, 0xc7, 0x00, 0x3f, 0xff, 0xff, 0xff, 0xc7, 0x00, 0x3f, 0xff, 0xff, 0xff, 0xcf, 0x80, 0x3f, 0xff, 0xdf, 0xff, 0xcf, 0x80, 0x7f, 0xff, 0xdf, 0xff, 0xdf, 0x80, 0x7f, 0xff, 0x9f, 0xff, 0xff, 0xc0, 0xff, 0xff, 0x8f, 0xff, 0xff, 0xc0, 0xff, 0xff, 0x87, 0xff, 0xff, 0xc0, 0xff, 0xff, 0x83, 0xff, 0xff, 0xc0, 0xff, 0xff, 0x83, 0xff, 0xff, 0xc0, 0xff, 0xff, 0x81, 0xff, 0xff, 0xc0, 0xff, 0xff, 0xc0, 0xff, 0xff, 0xc0, 0xff, 0xff, 0xc0, 0x7f, 0xff, 0xc0, 0x7f, 0xff, 0xe0, 0x3f, 0xff, 0xc0, 0x7f, 0xff, 0xe0, 0x1f, 0xff, 0x80, 0x3f, 0xff, 0xe0, 0x1f, 0xff, 0x80, 0x3f, 0xf8, 0xf0, 0x0f, 0xff, 0x80, 0x1f, 0xf8, 0x70, 0x0f, 0xff, 0x00, 0x1f, 0xf8, 0x00, 0x0f, 0xff, 0x00, 0x0f, 0xf8, 0x00, 0x07, 0xfe, 0x00, 0x07, 0xf8, 0x00, 0x07, 0xfc, 0x00, 0x03, 0xfc, 0x00, 0x07, 0xfc, 0x00, 0x01, 0xfc, 0x00, 0x0f, 0xf8, 0x00, 0x00, 0xfe, 0x00, 0x0f, 0xf0, 0x00, 0x00, 0x7f, 0x00, 0x0f, 0xc0, 0x00, 0x00, 0x1f, 0x00, 0x0f, 0x80, 0x00, 0x00, 0x03, 0x80, 0x1e, 0x00, 0x00, 0x00, 0x00, 0x00, 0x38, 0x00, 0x00};
// 'info_btn_ico_76x35', 76x35px
const unsigned char info_btn_ico_76x35 [350] PROGMEM = {0x00, 0x07, 0xfc, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x38, 0x03, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x00, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x80, 0x00, 0x30, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00, 0x40, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0a, 0x00, 0xe0, 0x0a, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x11, 0x01, 0xf0, 0x11, 0x0c, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10, 0x80, 0x00, 0x21, 0x1c, 0x00, 0x00, 0x00, 0x00, 0x00, 0x20, 0x40, 0x00, 0x40, 0x3f, 0xff, 0xff, 0xff, 0xff, 0xf0, 0x40, 0x21, 0xf0, 0x80, 0x7f, 0xff, 0xff, 0xff, 0xff, 0xf0, 0x40, 0x16, 0x0d, 0x00, 0xff, 0xc0, 0xff, 0xff, 0xff, 0xf0, 0x40, 0x08, 0x02, 0x01, 0xff, 0xc0, 0xff, 0xff, 0xff, 0xf0, 0x80, 0x10, 0x01, 0x03, 0xff, 0x3f, 0x3f, 0xff, 0xff, 0xf0, 0x80, 0x10, 0x01, 0x07, 0xff, 0x3f, 0x3f, 0xff, 0xff, 0xf0, 0x81, 0x20, 0x40, 0x8f, 0xff, 0xff, 0x3f, 0xff, 0xff, 0xf0, 0x83, 0x20, 0xe0, 0x9f, 0xff, 0xff, 0x3f, 0xff, 0xff, 0xf0, 0x87, 0x21, 0xf0, 0xbf, 0xff, 0xfc, 0xff, 0xff, 0xff, 0xf0, 0x83, 0x20, 0xe0, 0x9f, 0xff, 0xfc, 0xfe, 0x10, 0x63, 0xf0, 0x81, 0x20, 0x40, 0x8f, 0xff, 0xff, 0x3d, 0xf7, 0xdd, 0xf0, 0x80, 0x10, 0x01, 0x07, 0xff, 0xff, 0x3d, 0xf7, 0xdf, 0xf0, 0x80, 0x10, 0x01, 0x03, 0xff, 0x3f, 0x3e, 0x31, 0xdf, 0xf0, 0x40, 0x08, 0x02, 0x01, 0xff, 0x3f, 0x3f, 0xd7, 0xdf, 0xf0, 0x40, 0x16, 0x0d, 0x00, 0xff, 0xc0, 0xff, 0xd7, 0xdd, 0xf0, 0x40, 0x21, 0xf0, 0x80, 0x7f, 0xc0, 0xfc, 0x30, 0x63, 0x70, 0x20, 0x40, 0x00, 0x40, 0x3f, 0xff, 0xff, 0xff, 0xff, 0xf0, 0x10, 0x80, 0x00, 0x21, 0x1c, 0x00, 0x00, 0x00, 0x00, 0x00, 0x11, 0x01, 0xf0, 0x11, 0x0c, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0a, 0x00, 0xe0, 0x0a, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00, 0x40, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x80, 0x00, 0x30, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x00, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x38, 0x03, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x07, 0xfc, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
// 'cpp_ico_flame_16x20', 16x20px
const unsigned char cpp_ico_flame_16x20 [40] PROGMEM = {0x01, 0x80, 0x03, 0x00, 0x07, 0x00, 0x07, 0x00, 0x0f, 0x80, 0x0f, 0xc0, 0x07, 0xe0, 0x07, 0xf0, 0x17, 0xf8, 0x13, 0xfc, 0x3f, 0xfe, 0x7e, 0xfe, 0x7e, 0xff, 0xfe, 0x7f, 0xfe, 0x3f, 0xf9, 0x1f, 0xf8, 0x1f, 0x7c, 0x1e, 0x3e, 0x1e, 0x0f, 0x38};
// 'cpp_ico_snow_17x20', 17x20px
const unsigned char cpp_ico_snow_17x20 [60] PROGMEM = {0x00, 0x80, 0x00, 0x04, 0x90, 0x00, 0x04, 0x90, 0x00, 0x02, 0xa0, 0x00, 0x91, 0xc4, 0x80, 0x50, 0x85, 0x00, 0x30, 0x86, 0x00, 0xca, 0xa9, 0x80, 0x06, 0xb0, 0x00, 0x01, 0xc0, 0x00, 0x01, 0xc0, 0x00, 0x06, 0xb0, 0x00, 0xca, 0xa9, 0x80, 0x30, 0x86, 0x00, 0x50, 0x85, 0x00, 0x91, 0xc4, 0x80, 0x02, 0xa0, 0x00, 0x04, 0x90, 0x00, 0x04, 0x90, 0x00, 0x00, 0x80, 0x00};
// 'cpp_ico_tempon_9x20', 9x20px
const unsigned char cpp_ico_tempon_9x20 [40] PROGMEM = {0x1c, 0x00, 0x22, 0x00, 0x22, 0x00, 0x22, 0x00, 0x2a, 0x00, 0x2a, 0x00, 0x2a, 0x00, 0x2a, 0x00, 0x2a, 0x00, 0x2a, 0x00, 0x2a, 0x00, 0x2a, 0x00, 0x2a, 0x00, 0x49, 0x00, 0x9c, 0x80, 0x9c, 0x80, 0x9c, 0x80, 0x49, 0x00, 0x41, 0x00, 0x3e, 0x00};
// 'cpp_ico_tempoff_15x20', 15x20px
const unsigned char cpp_ico_tempoff_15x20 [40] PROGMEM = {0x03, 0x80, 0xc4, 0x46, 0xe4, 0x4e, 0x74, 0x5c, 0x39, 0x38, 0x1d, 0x70, 0x0e, 0xe0, 0x07, 0xc0, 0x03, 0x80, 0x07, 0xc0, 0x0e, 0xe0, 0x1d, 0x70, 0x39, 0x38, 0x71, 0x1c, 0xe3, 0x8e, 0xd3, 0x96, 0x13, 0x90, 0x09, 0x20, 0x08, 0x20, 0x07, 0xc0};
// 'cpp_ico_wifi_9x7', 9x7px
const unsigned char cpp_ico_wifi_9x7 [14] PROGMEM = {0x7f, 0x00, 0x80, 0x80, 0x3e, 0x00, 0x41, 0x00, 0x1c, 0x00, 0x00, 0x00, 0x08, 0x00};
// 'cpp_ico_swing_13x7', 13x7px
const unsigned char cpp_ico_swing_13x7 [14] PROGMEM = {0x10, 0x40, 0x30, 0x60, 0x7d, 0xf0, 0xfd, 0xf8, 0x7d, 0xf0, 0x30, 0x60, 0x10, 0x40};
// 'cpp_ico_updown_7x13', 7x13px
const unsigned char cpp_ico_updown_7x13 [13] PROGMEM = {0x10, 0x38, 0x7c, 0xfe, 0x38, 0x38, 0x00, 0x38, 0x38, 0xfe, 0x7c, 0x38, 0x10};
// 'cpp_mico_clock_7x7', 7x7px
const unsigned char cpp_mico_clock_7x7 [7] PROGMEM = {0x38, 0x54, 0x92, 0x9a, 0x82, 0x44, 0x38};
// 'cpp_mico_auto_7x7', 7x7px
const unsigned char cpp_mico_auto_7x7 [7] PROGMEM = {0x38, 0x44, 0x02, 0x02, 0xe2, 0xc4, 0xb8};
// 'cpp_mico_lock_7x7', 7x7px
const unsigned char cpp_mico_lock_7x7 [7] PROGMEM = {0x38, 0x44, 0x44, 0xfe, 0xee, 0xee, 0x7c};
// 'cpp_mico_point_7x7', 7x7px
const unsigned char cpp_mico_point_7x7 [7] PROGMEM = {0x38, 0x6c, 0xe6, 0x82, 0xe6, 0x6c, 0x38};
// 'cpp_mico_swing_7x7', 7x7px
const unsigned char cpp_mico_swing_7x7 [7] PROGMEM = {0x00, 0x28, 0x6c, 0xee, 0x6c, 0x28, 0x00};
// 'cpp_mico_updown_7x7', 7x7px
const unsigned char cpp_mico_updown_7x7 [7] PROGMEM = {0x10, 0x38, 0x7c, 0x00, 0x7c, 0x38, 0x10};


// =====================================
// OLED
// =====================================

/* This setup are using the Adafruit SH1106 based 1.3 inch display.
    Provisions are made in the code (and commented out), for SSD1306 displays.
    Search code for 1306 and uncomment ans SD110 and comment out
    */

// Adafruit_SSD1306 display( //Use with SSD1306 displays
// BE WARE OF PINOUT!
Adafruit_SH1106G display( //Use with SH110x displays//
  SCREEN_WIDTH,
  SCREEN_HEIGHT,
  &Wire,
  OLED_RESET
);
bool oledReady = false;


unsigned long lastDisplayUpdate = 0;            // Time of last display update
unsigned long lastOledActivity = 0;             // Time of last OLED (button) activity
bool oledSleeping = false;                      // OLED sleeping or not
unsigned long lastSetupScreen = 0;              // Time of opening setup-screen
unsigned long lastInfoScreen = 0;               // Time of opening info-screen

// =====================================
// DS3231 REAL TIME CLOCK
// =====================================

RTC_DS3231 rtc;
bool rtcReady = false;

// NTC or RTC clock
enum TimeSource {
  TIME_UNKNOWN,
  TIME_RTC,
  TIME_NTP,
  TIME_ERR
};
TimeSource timeSource = TIME_UNKNOWN;

String defaultTimezone = "CET-1CEST,M3.5.0,M10.5.0/3";
String posixTimezone = defaultTimezone;

unsigned long lastRtcSync = 0;
volatile bool ntpSynchronized = false; // Real Time Clock synced with NTP

const unsigned long RTC_SYNC_INTERVAL = 86400000UL; // Sync RTC with NTP once a day

// =====================================
// AHT temperature and humidity sensor
// =====================================

AlashAHT aht;

float temperature   = 21.5; // just an initial value (in Celsius) for temp
float lastTemperatures[10] = {0,0,0,0,0,0,0,0,0,0};
float humidity      = 40;      // just an initial value (%) for humidity
float tempCorrect   = 0;    // Calibration of temperature
float tempCorrectF  = 0;    // Calibration of temperature


// =====================================
// 433 MHz transmitter and receiver
// =====================================

// receiver only made available when ordered to receive codes
// with: receiver.enableReceive(RF_RX_PIN) and stopped with
// receiver.disableReceive()
RCSwitch receiver = RCSwitch();
int receiveCodes = 0;
int receivedNo = 0;
int receivedPulseLength = 0;
int receivedProtocol = 0;
long unsigned int lastReceivedValue = 0;
long unsigned int receivedValue = 0;
long unsigned int receivedCodes[] = {0, 0, 0, 0};
//Rf-codes are received and stored as strings, but convertet to char array befor transmission

RCSwitch transmitter = RCSwitch();
// codes usage {[start], [stop], [up], [down]}
int storedPulseLength = 385;
int storedProtocol = 1;
long unsigned int  storedCodes[] = {15973236, 15973240, 15973233, 15973234};

bool usePulse = USE_PULSLENGTH; // 'false' if not to use Protocol and PulseLength

// =====================================
// Preferences and filesystem
// =====================================

Preferences preferences;

// config-files to be stored in LittleFS flash memory
const char* wifi_prefs = "/config.txt"; // saved wifi credentials
const char* temp_file   = "/temp.txt";   // temporary storege during soft restart

// =====================================
// WEB SERVER
// =====================================

/* network credentials are kept in strings to easily move them around and store and read from file.
   must be converted to char before use with WiFi.begin and WiFi.softAPIP.
   char *cstr = str.data(); OR const char *cstr = str.c_str();
*/
// Access Point:
String assid     = "THERMOMETER";
String apassword = "dieselheat";  //can be NULL for no password
// Default WIFI CLIENT. Can be overwritten from prefs file.
String cssid     = "uthne";
String cpassword = "Aass1111";

bool wifiConnect = false; // if connected as WiFi client
unsigned long lastWebUpdate = 0;

AsyncWebServer server(80);  // using ESPAsyncWebServer @ port 80
WebSocketsServer webSocket = WebSocketsServer(81); // @ port 81




void setup() {
  Serial.begin(115200); // start serial debug communication
  Wire.begin();  // start I2C communicatiom


  // inputs and outputs
  pinMode(BUTTON_PINS_2, INPUT_PULLUP);
  pinMode(BUTTON_PINS_3, INPUT_PULLUP);
  pinMode(BUTTON_PINS_4, INPUT_PULLUP);
  pinMode(BUTTON_PINS_5, INPUT_PULLUP);
  pinMode(BUTTON_PINS_1, INPUT_PULLUP);
  // 433 MHz modules
  pinMode(RF_RX_PIN, INPUT);  // 433 MHz receiver
  pinMode(RF_TX_PIN, OUTPUT); // 433 MHz transmitter
  digitalWrite(RF_TX_PIN, LOW);
  // LED for simple feedback
  pinMode(ACTIVE_LIGHT_OUT, OUTPUT);
  digitalWrite(ACTIVE_LIGHT_OUT, LOW);
  pinMode(HEATER_LIGHT_OUT, OUTPUT);
  digitalWrite(HEATER_LIGHT_OUT, LOW);

  // Adafruit OLED-display 
  oledReady = display.begin(
    // SSD1306_SWITCHCAPVCC, //Use with SSD1306 displays
    I2C_ADDRESS_SCREEN,
    true //Use with SH110x displays
  );
  if (!oledReady) {
    debugln(F("OLED screen allocation failed"));
    while (1) {
      digitalWrite(HEATER_LIGHT_OUT, HIGH);
      delay(500);
      digitalWrite(HEATER_LIGHT_OUT, LOW);
      delay(500);
    };
  } 
  else {
    display.clearDisplay();
    display.drawBitmap( // display startup logo
      43, 7, flame_42x57, 42, 57, WHITE);
    display.display();
    delay(3000);
  }

  // AlashAHT temperature and humidity
  if (!aht.begin(I2C_SDA, I2C_SCL)) {
    debugln(aht.errorText());
    debugln("");
    debugln(F("Failed to start temperature sensor!"));
    stopAlert("Failed to start", "temperature sensor!", 800, 200);
  }


  // Initialize DS3231 clock before WiFi
  rtcReady = rtc.begin();
  if (rtcReady) {
    debugln("DS3231 found");
    loadTimeFromRTC();
  } 
  else {
    timeSource = TIME_ERR;
    debugln("DS3231 not found");
  }


  // Try to start LitteFS filesystem in flash memory
  if (!LittleFS.begin(true)) {
    debugln(F("LittleFS could not initialize"));
    stopAlert("Could not initialize", "filesystem for preferences!", 200, 800);
  }


  // Read all preferences
  readAllPrefs();


  // Check if software reset.
  if (esp_reset_reason() == 3 || esp_reset_reason() == 12) {
    //1: ESP_RST_POWERON, 3: ESP_RST_SW, 5: ESP_RST_DEEPSLEEP, 12: SW_CPU_RESET, 15: RTCWDT_BROWN_OUT_RESET
    was_sw_reset = true;
    readReset(LittleFS, temp_file);
  } 
  else {
    CurrentHeat = HeatSet;
  }


  // set up transmitter with stored values
  transmitter.enableTransmit(RF_TX_PIN);
  transmitter.setRepeatTransmit(1);
  if (usePulse) {
    transmitter.setPulseLength(storedPulseLength);
    transmitter.setProtocol(storedProtocol);
  }

  getTemperature();
  // convert web and display values between C anf F and save
  doScale();


  /* Override wifi preferemces at startup:
      Button UP (1) forces WiFi, overiding "Do not connect to WiFi" – setting in prefs
      Button DOWN (3) skips WiFi setup, and forces Access Point mode.
  */
  buttonState2 = digitalRead(BUTTON_PINS_2);
  buttonState3 = digitalRead(BUTTON_PINS_3);


  // Try to connect to WiFi
  if ((buttonState2 == LOW || NoWifi == 0) && buttonState3 == HIGH) {

    readWifiPrefs(LittleFS, wifi_prefs);
    const char *ssid = cssid.c_str();
    const char *password = cpassword.c_str();

    debugln("SSID: " + cssid);
    debugln("Password: " + cpassword);

    WiFi.begin(ssid, password);  // start WiFi interface
    debugln("Establishing connection to WiFi with SSID: " + String(ssid));
    screenPrintAt ("Connecting to WiFi", 1, 0, 0, true);

    display.setCursor(0, 11);
    for (int c = 0; c < 20;) {
      delay(1000);
      debug(".");
      display.print(".");
      display.display();
      c = (WiFi.status() != WL_CONNECTED) ? c + 1 : 20;
    }
    if (WiFi.status() != WL_CONNECTED) {
      debugln("");
      debugln(F("WiFi connection failed!"));
      debug(F("Trying to set up WiFi Access Point."));
      screenPrintAt ("Failed to connect!", 1, 0, 0, true);
      screenPrintAt ("Setting up AP mode.", 1, 0, 11, false);
      delay(2000);
      wifiConnect = false;
    } 
    else {
      debugln("");
      debug(F("Connected to network with IP address: "));
      debugln(WiFi.localIP());
      display.clearDisplay();
      display.setTextSize(1);
      display.setTextColor(WHITE);
      display.setCursor(0, 47);
      display.print("SSID: " + String(ssid));
      display.setCursor(0, 57);
      display.print("IP:   ");
      display.print(WiFi.localIP());
      display.display();
      wifiConnect = true;
    }
  }
  // else set up Access Point
  if (wifiConnect == false) {

    /* Set up wifi in Access Point (AP) mode when button 1 is LOW (pressed),
       or if wifi client mode failed.
    */
    const char *ssid = assid.c_str();
    const char *password = apassword.c_str();
    IPAddress local_IP(192, 168, 1, 2);
    IPAddress gateway(192, 168, 1, 1);
    IPAddress subnet(255, 255, 255, 0);

    // Access Point setup
    debug("Setting up Access Point ... ");
    screenPrintAt ("Setting up AP: ", 1, 0, 0, true);
    if (WiFi.softAPConfig(local_IP, gateway, subnet)) {
      debugln(F("Ready."));
      display.print("Ready.");
      display.display();
    } 
    else {
      debugln(F("Failed!"));
      display.print("Failed!");
      display.display();
      while (1) {
        digitalWrite(HEATER_LIGHT_OUT, HIGH);
        delay(1000);
        digitalWrite(HEATER_LIGHT_OUT, LOW);
        delay(1000);
      }
    }

    debug(F("Starting Access Point ... "));
    screenPrintAt ("Starting AP: ", 1, 0, 11, false);
    if (!WiFi.softAP(ssid, password)) {
      debugln(F("Failed!"));
      display.print("Failed!");
      display.display();
      while (1) {
        digitalWrite(HEATER_LIGHT_OUT, HIGH);
        delay(1000);
        digitalWrite(HEATER_LIGHT_OUT, LOW);
        delay(1000);
      }
    } 
    else {
      display.print("Ready.");
      display.display();
      debugln(F("Ready!"));
      debugln("Wifi network: " + String(ssid));
      debug(F("IP address: "));
      debugln(WiFi.softAPIP());
      display.setTextSize(1);
      display.setTextColor(WHITE);
      display.setCursor(0, 47);
      display.print("SSID: " + String(ssid));
      display.setCursor(0, 57);
      display.print("IP:   ");
      display.print(WiFi.softAPIP());
      display.display();
    }
    buttonState2 == HIGH;
  }


  // NTP time server setup
  sntp_set_time_sync_notification_cb(onNtpSync);
  configTzTime(
    posixTimezone.c_str(),
    "pool.ntp.org",
    "time.google.com"
  );


  // webserver setup
  server.on("/", HTTP_GET, [](AsyncWebServerRequest * request) {
    request->send(LittleFS, "/index.html", "text/html"); // initial page
  });
  server.on("/settings", HTTP_GET, [](AsyncWebServerRequest * request) {
    request->send(LittleFS, "/settimgs.html", "text/html"); //setup page
  });
  server.on("/time", HTTP_GET, [](AsyncWebServerRequest * request) {
    request->send(LittleFS, "/time.html", "text/html"); //manual time adjust
  });
  server.on("/timezone", HTTP_GET, [](AsyncWebServerRequest * request) {
    request->send(LittleFS, "/timezone.html", "text/html"); //POSIX Time Zone page
  });
  server.onNotFound([](AsyncWebServerRequest * request) {
    request->send(404, "text/plain", "File not found"); // file not found
  });
  server.serveStatic("/", LittleFS, "/"); // set LittleFS as webserver root
  webSocket.begin(); 
  webSocket.onEvent(webSocketEvent);
  server.begin(); // must start after websocket


  // confirm button press with light and wait for button release
  while (digitalRead(BUTTON_PINS_2) == LOW) {
    digitalWrite(ACTIVE_LIGHT_OUT, HIGH);
  }
  while (digitalRead(BUTTON_PINS_3) == LOW) {
    digitalWrite(ACTIVE_LIGHT_OUT, HIGH);
  }
  digitalWrite(ACTIVE_LIGHT_OUT, LOW);


  // keep screen awake for (OLED_TIMEOUT_MS ms)
  lastOledActivity = millis();
}

void loop() {
  webSocket.loop();

  // 1. Check for changes and status
  checkStatus();

  // 2. Check temperature and heater start/stop
  checkHeating();

  // 3. BUTTONS
  checkButtons();
  checkStartButton();

  // 4. Update web through WebSocket.
  if (millis() - lastWebUpdate >= LOOP_WEB_DELAY_MS) {
    lastWebUpdate = millis();
    updateWeb();
  }

  // 5. OLED
  updateDisplay();


  // 6. Check if OLED can go to sleep
  checkOLEDSleep();

  // 7. Check radio receiver
  checkReceiver();

  // 8. Update DS3231 from NTP
  syncRTCFromNTP();

  delay(20);
}

// =====================================================
// LOOP CALLS
// =====================================================

// 1.
void checkStatus() {
  if (millis() - lastQuarantine >= QUARANTINE_TIMEOUT_MS && Quarantine != 0) {
    Quarantine = 0;
    digitalWrite(HEATER_LIGHT_OUT, LOW);
    lastQuarantine = 0;
    if (Heating == 1) {   // starting
      Heating = 2;        // running
      digitalWrite(HEATER_LIGHT_OUT, HIGH);
    }
    if (Heating == 3) {   // stopping
      Heating = 0;        // not running
      digitalWrite(HEATER_LIGHT_OUT, LOW);
    }
  }


  if ((*portOutputRegister(digitalPinToPort(ACTIVE_LIGHT_OUT)) 
      & digitalPinToBitMask(ACTIVE_LIGHT_OUT)) != Active) {
      // Reading the actual port register for correct reading, regardless of pin "drain"
    int a_state = (Active == 1) ? HIGH : LOW;
    digitalWrite(ACTIVE_LIGHT_OUT, a_state);
  }
  
  if (Quarantine == 1) {
    if (millis() - lastLedBlink > LED_BLINK_MS ) {
      int h_state = (digitalRead(HEATER_LIGHT_OUT) == HIGH) ? LOW : HIGH;
      digitalWrite(HEATER_LIGHT_OUT, h_state);
      lastLedBlink = millis();
    }
  }

  if (was_sw_reset && millis() > 30000)
    was_sw_reset = false;

  int lim = (Fahrenheit == 1) ? 9 : 5;

  if (AutoStep == 1 && temperature + lim < MaxValue - SwingValue) {
    if (CurrentHeat < HeatSteps) {
      // run full at blast if temp is 7<>9 F / 5<>6 C below swing and Automatic step control
      if (millis() - lastBoostStep > BOOST_STEP_MS) {
        send_radio(UP, 1);
        CurrentHeat += 1;
      }
      else {
        lastBoostStep = 0;
      }
    }
  } else {
    if (CurrentHeat != HeatSet) {
      if (CurrentHeat > HeatSet) {
        //int diff = CurrentHeat - HeatSet;
        if (millis() - lastBoostStep > BOOST_STEP_MS) {
          send_radio(DOWN, 1);
          CurrentHeat -= 1;
        }
        //CurrentHeat = HeatSet;
      } 
      else if (CurrentHeat < HeatSet) {
        //int diff = HeatSet - CurrentHeat;
        if (millis() - lastBoostStep > BOOST_STEP_MS) {
          send_radio(UP, 1);
          CurrentHeat += 1;
        }
        //CurrentHeat = HeatSet;
      }
      else {
        lastBoostStep = 0;
      }
    }
  }

  if (adjustHasChanged) {
    //getTemperature before doScale
    getTemperature();
    doScale();
    debugln("Broadcasting changes.");
    send_welcome();
    adjustHasChanged = false;
  }
}

// 2.
void checkHeating() {

  if (Quarantine == 1)
    return;

  if ( (temperature >= MaxValue && Active == 1 && Heating != 0)
       || (Active == 0 && Heating != 0) ) {

    send_radio(STOP, 5);
    Quarantine = 1;
    lastSignal = 0;
    lastQuarantine = millis();
    lastTimestamp = doTimestamp();
    lastTempstamp = CurrValue;
    Heating = 3;
    adjustHasChanged = true;
  }
  if (temperature <= (MaxValue - SwingValue) && Active == 1 && Heating == 0) {

    if (SyncHeat == 1) {
      send_radio(DOWN, HeatSteps);
      send_radio(UP, CurrentHeat - 1);
    }
    send_radio(START, 5);
    Quarantine = 1;
    lastSignal = millis();
    lastQuarantine = millis();
    lastTimestamp = doTimestamp();
    lastTempstamp = CurrValue;
    Heating = 1;
    adjustHasChanged = true;
  } else if (Heating == 1 && Active == 1 && temperature < MaxValue
             && (millis() - lastSignal >= REPEAT_SIGNAL_MS && RepeatSignal == 1) ) {

    send_radio(START, 1);
    lastSignal = millis();
    Heating = 1;
  }

}

// 3.
void checkButtons() {

  buttonState2 = digitalRead(BUTTON_PINS_2);
  buttonState3 = digitalRead(BUTTON_PINS_3);
  buttonState4 = digitalRead(BUTTON_PINS_4);
  buttonState5 = digitalRead(BUTTON_PINS_5);

  if (buttonState2 == LOW || buttonState3 == LOW
      || buttonState4 == LOW || buttonState5 == LOW) {

    if (oledSleeping == true) {
      wakeOLED();
      updateDisplay();
      delay(1000);
    }
    else {
      if (buttonState2 == LOW && KeyLock == 0) {
        if (MaxValue < MaxTemp) MaxValue += 1;
        delay(BUTTON_REPEAT_DELAY);
        adjustHasChanged = true;
        lastOledActivity = millis();
      }
      if (buttonState3 == LOW && KeyLock == 0) {
        if (MaxValue > MinTemp) MaxValue -= 1;
        delay(BUTTON_REPEAT_DELAY);
        adjustHasChanged = true;
        lastOledActivity = millis();
      }
      if (buttonState3 == LOW && KeyLock != 0 && lastInfoScreen != 0) {
        KeyLock = 0;
        delay(BUTTON_REPEAT_DELAY);
      }
      if (buttonState4 == LOW && KeyLock == 0) {
        if (SwingValue > MinSwing) SwingValue -= 1;
        delay(BUTTON_REPEAT_DELAY);
        adjustHasChanged = true;
        lastOledActivity = millis();
      }
      if (buttonState5 == LOW && KeyLock == 0) {
        if (SwingValue < MaxSwing) SwingValue += 1;
        delay(BUTTON_REPEAT_DELAY);
        adjustHasChanged = true;
        lastOledActivity = millis();
      }
    }
  }
}
void checkStartButton() {
  // More functions will be added to this button later
  buttonState1 = digitalRead(BUTTON_PINS_1);

  // prevent crossfeed due to 3.3 volt drop
  if (buttonState2 == LOW || buttonState3 == LOW
      || buttonState4 == LOW || buttonState5 == LOW)
    return;


  if (oledSleeping == true) {
    if (buttonState1 == LOW) {
      wakeOLED();
      updateDisplay();
      delay(1000);
    }
  } else {
    if (buttonState1 == LOW && lastbuttonState1 == HIGH) {
      pressedTime = millis();
    }
    if (buttonState1 == HIGH && lastbuttonState1 == LOW) {
      if (millis() - pressedTime >= SHORT_PRESS_MS) {
        lastSetupScreen = 0;
        lastInfoScreen = 0;
        pressedTime = 0;
        buttonState1 == HIGH;
        lastbuttonState1 == HIGH;
        if (KeyLock == 0) {
          thermoActive();
        }
      } else {
        if (lastSetupScreen == 0) {
          if (lastInfoScreen == 0) {
            lastSetupScreen = millis();
          } else {
            lastInfoScreen = 0;
          }
        } else {
          lastInfoScreen = millis();
          lastSetupScreen = 0;
        }
        buttonState1 == HIGH;
        lastbuttonState1 == HIGH;
      }
      lastOledActivity = millis();
    }
    lastbuttonState1 = buttonState1;
  }

}

// 4.
void updateWeb() {

  if (adjustHasChanged)  // hold updates until changes are implemented
    return;

  getTemperature();
  /* Sending values to web clients through Web Sockets
    Values are broadcast as as a nested array with value type="status" and
    an array of values in "value"
  */
  String jsonString = "";
  JsonDocument doc;
  JsonObject object = doc.to<JsonObject>();
  object["type"] = "status";
  JsonArray value = object["value"].to<JsonArray>();

  value.add(CurrValue);     // 0
  value.add(Active);        // 1
  value.add(Heating);       // 2
  value.add(Quarantine);    // 3
  value.add(CurrentHeat);   // 4
  value.add(lastTempstamp);  // 5
  value.add(lastTimestamp); // 6
  value.add(doTimestamp()); // 7

  serializeJson(doc, jsonString);
  webSocket.broadcastTXT(jsonString);

}

// 5.
void updateDisplay() {

  if (!oledReady || oledSleeping)
    return;

  if (millis() - lastSetupScreen <=
      SETUP_TIMEOUT_MS) {
    showSetupScreen();
    return;
  }
  lastSetupScreen = 0;
  if (millis() - lastInfoScreen <=
      SETUP_TIMEOUT_MS) {
    showInfoScreen();
    return;
  }
  lastInfoScreen = 0;

  display.clearDisplay();

  // HEADER
  drawMainHeader();

  // MAIN SCREEN
  // Current temperature
  char dspTempChar[5]; // make a consistand display with char* ouput
  dtostrf(temperature, 4, 1, dspTempChar); // converting float into XX.X* char*
  display.setTextSize(3);
  int tempIndent = (temperature < 10) ? 21 : 30;
  display.setCursor(tempIndent, 13);
  display.print(dspTempChar);

  // Heating symbol
  if (Heating == 1 || Heating == 2 || Heating == 3) {
    display.drawBitmap(4, 14, cpp_ico_flame_16x20, 16, 20, WHITE);
  } else {
    display.drawBitmap(3, 14, cpp_ico_snow_17x20, 17, 20, WHITE);
  }
  // Thermostat symbol
  if (Active == 1) {
    display.drawBitmap(111, 14, cpp_ico_tempon_9x20, 9, 20, WHITE);
  } else {
    display.drawBitmap(108, 14, cpp_ico_tempoff_15x20, 15, 20, WHITE);
  }

  // Max temperature
  display.drawBitmap(2, 38, cpp_ico_updown_7x13, 7, 13, WHITE);
  display.setTextSize(2);
  display.setCursor(15, 37);
  display.print(MaxValue);

  // Swing
  display.setTextSize(2);
  int swingIndent = (SwingValue >= 10) ? 88 : 100;
  display.setCursor(swingIndent, 37);
  display.print(SwingValue);
  display.drawBitmap(115, 41, cpp_ico_swing_13x7, 13, 7, WHITE);

  // Unit
  display.drawCircle(55, 38, 2, WHITE);
  display.setTextSize(2);
  display.setCursor(60, 37);
  if (Fahrenheit == 1) {
    display.print("F");
  } else {
    display.print("C");
  }

  // FOOTER
  drawMainFooter();

  display.display();
}
void showSetupScreen() {
  // Network info screen
  if (!oledReady)
    return;

  display.clearDisplay();

  // HEADER
  drawMainHeader();

  // MAIN SCREEN
  // Network info
  if (WiFi.status() == WL_CONNECTED) {
    display.drawBitmap(0, 15, cpp_ico_wifi_9x7, 9, 7, WHITE);
    display.drawBitmap(1, 26, cpp_mico_point_7x7, 7, 7, WHITE);
    display.setCursor(15, 15);
    display.print(cssid);
    display.setCursor(15, 26);
    display.print(WiFi.localIP());
  } else {
    display.drawBitmap(0, 15, cpp_ico_wifi_9x7, 9, 7, WHITE);
    display.drawBitmap(1, 26, cpp_mico_lock_7x7, 7, 7, WHITE);
    display.drawBitmap(1, 37, cpp_mico_point_7x7, 7, 7, WHITE);
    display.setCursor(15, 15);
    display.print(assid);
    display.setCursor(15, 26);
    display.print(apassword);
    display.setCursor(15, 37);
    IPAddress IP = WiFi.softAPIP();
    display.print(IP);
  }

  // FOOTER
  drawSecondFooter();

  display.display();
}
void showInfoScreen() {
  // Network info screen
  if (!oledReady)
    return;

  display.clearDisplay();

  // HEADER
  drawMainHeader();

  // MAIN SCREEN
  display.drawBitmap( // display image
    24, 14, info_btn_ico_76x35, 76, 35, WHITE);

  // FOOTER
  drawSecondFooter();

  display.display();
}

// 6.
void checkOLEDSleep() {

  if (!oledReady || oledSleeping)
    return;

  if (millis() - lastOledActivity >=
      OLED_TIMEOUT_MS) {

    preferences.begin("settings", false);
    if (preferences.isKey("keylock")) {
      KeyLock = preferences.getUChar("keylock");
    }
    preferences.end();

    //display.ssd1306_command(SSD1306_DISPLAYOFF); //Use with SSD1306 displays
    display.oled_command(SH110X_DISPLAYOFF); //Use with SH110x displays
    oledSleeping = true;
    debugln("OLED screen saver active");
  }
}

// 7.
void checkReceiver() {

  if (receiveCodes != 1)
    return;

  Quarantine = 1;
  lastQuarantine = millis();

  if (receiver.available()) {
    receivedValue = receiver.getReceivedValue();
    receivedPulseLength = receiver.getReceivedDelay();
    receivedProtocol = receiver.getReceivedProtocol();

    if (receivedValue != lastReceivedValue) {
      receivedCodes[receivedNo] = receivedValue;
      lastReceivedValue = receivedValue;

      sendJson("clone", String(receivedNo));

      receivedNo += 1;
      if (receivedNo >= 4) {
        receiveCodes = 0;
        receivedNo = 0;
        lastReceivedValue = 0;
        Quarantine = 0;
        lastQuarantine = 0;
        receiver.disableReceive();
        for (int i = 0; i < 4; i++) {
          debugln(receivedCodes[i]);
        }
      } else {
        receiver.resetAvailable();
      }
      delay(200);
    }
  }
}

// 8.
void syncRTCFromNTP() {

  if (!rtcReady)
    return;

  if (!ntpSynchronized)
    return;

  if (!clockValid())
    return;

  if (!WL_CONNECTED || SyncClock == 0)
    return;

  if (lastRtcSync != 0 &&
      millis() - lastRtcSync <
      RTC_SYNC_INTERVAL) {

    return;
  }

  time_t now = time(nullptr);
  rtc.adjust(
    DateTime((uint32_t)now)
  );
  timeSource = TIME_NTP;
  lastRtcSync = millis();
  ntpSynchronized = false;
  debugln("DS3231 synchronized with NTP");
}


// =====================================================
// HELPERS
// =====================================================

void thermoActive() {
  if (Quarantine == 1)
    return;
  
  Active = (Active == 0) ? 1 : 0;
}

void getTemperature() {
  //AHT30 Temperature and humidity sensor
  // temperature() °C | temperatureF() °F | humidity() % | dewPoint() °C | heatIndex() feels-like °C
  // we're taking an average of the last 10 samples
  float newTemp; 
  float allTemp = 0;
  if (Fahrenheit == 1) {
    newTemp = aht.temperatureF() + tempCorrectF;
  } else {
    newTemp = aht.temperature() + tempCorrect;
  }

  if (Fahrenheit != CurrentScale) {
    //re-fill lastTemperatures array with newTemp if scale has changed
    for (int i = 1; i < 9; i++) {
      lastTemperatures[i] = newTemp;
    }
  } else {
    // move values in array +one place (or fill with newTemp if 0)
    for (int i = 8; i >= 0; i--) {
      if (lastTemperatures[i] == 0) {
        lastTemperatures[i + 1] = newTemp;
        allTemp += newTemp;
      } else {
        lastTemperatures[i + 1] = lastTemperatures[i];
        allTemp += lastTemperatures[i + 1];
      }
    }
  }
  lastTemperatures[0] = newTemp;
  allTemp += newTemp;
  // make average of last 10 samples;
  temperature = allTemp / 10;

  CurrValue = (int)(temperature * 10);
  humidity = aht.humidity();
}

int doFahrenheit(int val) {
  int rVal = (int)roundf(val * 9.0f / 5.0f + 32.0f);
  return rVal;
}

int doCelsius(int val) {
  int rVal = (int)roundf((val - 32.0f) * 5.0f / 9.0f);
  return rVal;
}

void doScale() {
  if (Fahrenheit == 1) {

    if (CurrentScale == 0) {

      int MinValue = MaxValue - SwingValue;
      MaxValue     = (int)roundf(MaxValue * 9.0f / 5.0f + 32.0f);
      MaxValue     = constrain(MaxValue, MIN_TEMP_F, MAX_TEMP_F);
      MinValue     = (int)roundf(MinValue * 9.0f / 5.0f + 32.0f);
      SwingValue   = MaxValue - MinValue;
      SwingValue   = constrain(SwingValue, MIN_SWING_F, MAX_SWING_F);
      MaxTemp      = MAX_TEMP_F;     // Max possible temp for display and web
      MinTemp      = MIN_TEMP_F;     // Min possible temp for display and web
      MaxSwing     = MAX_SWING_F;    // Max temperature swing for display and web
      MinSwing     = MIN_SWING_F;    // Min temperature swing for display and web
      CurrentScale = 1;
      preferences.begin("settings", false);
      preferences.putUChar("maxvalue", MaxValue);
      preferences.putUChar("maxswing", MaxSwing);
      preferences.putUChar("currentscale", CurrentScale);
      preferences.end();
    }

  } else {

    if (CurrentScale == 1) {

      int MinValue = MaxValue - SwingValue;
      MaxValue     = (int)roundf((MaxValue - 32.0f) * 5.0f / 9.0f);
      MaxValue     = constrain(MaxValue, MIN_TEMP, MAX_TEMP);
      MinValue     = (int)roundf((MinValue - 32.0f) * 5.0f / 9.0f);
      SwingValue   = MaxValue - MinValue;
      SwingValue   = constrain(SwingValue, MIN_SWING, MAX_SWING);
      MaxTemp      = MAX_TEMP;     // Max possible temp for display and web
      MinTemp      = MIN_TEMP;     // Min possible temp for display and web
      MaxSwing     = MAX_SWING;    // Max temperature swing for display and web
      MinSwing     = MIN_SWING;    // Min temperature swing for display and web
      CurrentScale = 0;
      preferences.begin("settings", false);
      preferences.putUChar("maxvalue", MaxValue);
      preferences.putUChar("maxswing", MaxSwing);
      preferences.putUChar("currentscale", CurrentScale);
      preferences.end();
    }

  }
}

String doTimestamp() {
  String timeString;
  if (clockValid()) {
    time_t now = time(nullptr);
    struct tm t;
    localtime_r(&now, &t);
    char buffer[6];
    snprintf(
      buffer,
      sizeof(buffer),
      "%02d:%02d",
      t.tm_hour,
      t.tm_min
    );
    timeString = String(buffer);
  } else {
    timeString = "--:--";
  }
  return timeString;
}

void send_welcome() {

  getTemperature();
  /* Sending values to web clients through Web Sockets
    Values are broadcast as as a nested array with value type="welcome" and
    an array of values in "value"
  */
  String jsonString = "";
  JsonDocument doc;
  JsonObject object = doc.to<JsonObject>();
  object["type"] = "welcome";
  JsonArray value = object["value"].to<JsonArray>();

  value.add(temperature);   // 0
  value.add(humidity);      // 1
  value.add(tempCorrect);   // 2
  value.add(tempCorrectF);  // 3
  value.add(CurrValue);     // 4
  value.add(MaxValue);      // 5
  value.add(SwingValue);    // 6
  value.add(MaxTemp);       // 7
  value.add(MinTemp);       // 8
  value.add(MaxSwing);      // 9
  value.add(MinSwing);      // 10
  value.add("--");          // 11
  value.add(HeatSteps);     // 12
  value.add(HeatSet);       // 13
  value.add(CurrentHeat);   // 14
  value.add(Fahrenheit);    // 15
  value.add(SyncHeat);      // 16
  value.add(AutoStep);      // 17
  value.add(RepeatSignal);  // 18
  value.add(KeyLock);       // 19
  value.add(NoWifi);        // 20
  value.add(SyncClock);     // 21
  value.add("--");          // 22
  value.add(Active);        // 23
  value.add(Heating);       // 24
  value.add(Quarantine);    // 25
  value.add("--");          // 26
  value.add(lastTempstamp); // 27
  value.add(lastTimestamp );// 28
  value.add(posixTimezone); // 29
  value.add(doTimestamp());  // 30

  serializeJson(doc, jsonString);
  webSocket.broadcastTXT(jsonString);
}

void send_radio(int val, int repeat) {

  repeat = constrain(repeat, 1, 15);

  if (usePulse) {
    transmitter.setPulseLength(receivedPulseLength);
    transmitter.setProtocol(receivedProtocol);
  }
  for (int i = 1; i <= repeat; i++) {
    transmitter.send(storedCodes[val], 24);
    delay(500);
  }
  if (usePulse) {
    transmitter.setPulseLength(storedPulseLength);
    transmitter.setProtocol(storedProtocol);
  }
  updateWeb();
  debug(val);
  debugln(F(" was sent to the heater."));
}

void send_test(int val, int repeat) {

  repeat = constrain(repeat, 1, 15);

  if (usePulse) {
    transmitter.setPulseLength(receivedPulseLength);
    transmitter.setProtocol(receivedProtocol);
  }
  for (int i = 0; i < repeat; i++) {
    transmitter.send(receivedCodes[val], 24);
    delay(100);
  }
  if (usePulse) {
    transmitter.setPulseLength(storedPulseLength);
    transmitter.setProtocol(storedProtocol);
  }
  debug(val);
  debugln(F(" was sent to the heater."));
}

void soft_reset() {
  // Saving status in case thermostat and heater is running
  // ---Not implemented yeat, blocked by web interface
  // ---Must be tested out IRL
  display.fillRect(0, 10, 128, 42, BLACK);
  display.setTextColor(WHITE);
  display.setCursor(0, 37);
  display.write("Restarting...");
  display.display();
  sendJson("message", "HOLD MY BEER!<br>...I'm rebooting.");
  //listDir(LittleFS, "/", 0);
  //debugln("");
  deleteFile(LittleFS, temp_file);
  File file = LittleFS.open(temp_file, FILE_WRITE);
  if (!file) {
    debugln(F("Failed to create file"));
  } else {
    JsonDocument doc_fw;
    doc_fw["acti"] = Active;
    doc_fw["heat"] = Heating;
    doc_fw["last"] = lastTimestamp;
    doc_fw["temp"] = temperature;
    doc_fw["hset"] = HeatSet;
    doc_fw["curh"] = CurrentHeat;
    if (serializeJson(doc_fw, file) == 0) {
      debugln(F("Failed to write to file"));
    } else {
      debugln(F("Preferences saved"));
    }
    file.close();
  }
  sendJson("reload", "20000");
  //readFile(LittleFS, temp_file);
  //debugln("");
  //listDir(LittleFS, "/", 0);
  delay(1000);
  ESP.restart();
}

// =====================================================
// OLED:
// =====================================================


void drawMainHeader () {
  // SCREEN HEADER
  // Network
  display.drawBitmap(0, 0, cpp_ico_wifi_9x7, 9, 7, WHITE);
  display.setTextSize(1);
  display.setCursor(12, 0);
  display.print(WiFi.status() == WL_CONNECTED ? "WiFi" : "AP");

  // Clock status
  display.setCursor(72, 0);
  switch (timeSource) {
    case TIME_NTP:
      display.print("NTP");
      break;
    case TIME_RTC:
      display.print("RTC");
      break;
    case TIME_ERR:
      display.print("ERR");
      break;
    default:
      display.print("---");
      break;
  }

  // Clock
  display.setCursor(98, 0);
  if (clockValid()) {
    time_t now = time(nullptr);
    struct tm t;
    localtime_r(&now, &t);
    display.printf(
      "%02d:%02d",
      t.tm_hour,
      t.tm_min
    );
  } else {
    display.print("--:--");
  }

  // Horizontal separator
  display.drawFastHLine(0, 9, 128, WHITE);
}

void drawMainFooter() {
  // SCREEN FOOTER
  int iconLine = 121;
  // Horizontal separator
  display.drawFastHLine(0, 53, 128, WHITE);

  // Status (left bottom)
  display.setTextSize(1);
  display.setCursor(0, 56);
  if (receiveCodes != 1) {
    if (was_sw_reset) {
      display.print("Software reset!");
    } else {
      display.setCursor(0, 56);
      int step = 0;
      for (int i = 1; i <= HeatSteps; i++) {
        if (i <= CurrentHeat) {
          display.fillRect(step, 56, 4, 7, WHITE);
        } else {
          display.drawRect(step, 56, 4, 7, WHITE);
        }
        step += 5;
      }
    }
  } else if (receiveCodes == 1) {
    if (receivedNo == 0)
      display.print("Press START");
    if (receivedNo == 1)
      display.print("Press STOP");
    if (receivedNo == 2)
      display.print("Press UP");
    if (receivedNo == 3)
      display.print("Press DOWN");
  }

  // Micro status icons (right bottm)
  if (KeyLock == 1) {
    display.drawBitmap(iconLine, 56, cpp_mico_lock_7x7, 7, 7, WHITE);
    iconLine -= 9;
  }
  if (AutoStep == 1) {
    display.drawBitmap(iconLine, 56, cpp_mico_auto_7x7, 7, 7, WHITE);
    iconLine -= 9;
  }
  if (SyncClock == 1) {
    display.drawBitmap(iconLine, 56, cpp_mico_clock_7x7, 7, 7, WHITE);
    iconLine -= 9;
  }
}

void drawSecondFooter() {
  // SCREEN FOOTER
  int iconLine = 121;
  // Horizontal separator
  display.drawFastHLine(0, 53, 128, WHITE);

  display.setTextSize(1);
  display.setCursor(0, 56);

  if (was_sw_reset) {
    display.print("Software reset!");
  } else {
    char dspTempChar[5]; // make a consistant display with char* ouput
    dtostrf(temperature, 4, 1, dspTempChar); // converting float into XX.X* char*
    display.print(dspTempChar);

    display.setCursor(40, 56);
    display.print(MaxValue);
    display.drawBitmap(30, 56, cpp_mico_updown_7x7, 7, 7, WHITE);

    display.setCursor(70, 56);
    display.print(SwingValue);
    display.drawBitmap(60, 56, cpp_mico_swing_7x7, 7, 7, WHITE);
  }
  if (KeyLock == 1) {
    display.drawBitmap(iconLine, 56, cpp_mico_lock_7x7, 7, 7, WHITE);
    iconLine -= 9;
  }
  if (AutoStep == 1) {
    display.drawBitmap(iconLine, 56, cpp_mico_auto_7x7, 7, 7, WHITE);
    iconLine -= 9;
  }
  if (SyncClock == 1) {
    display.drawBitmap(iconLine, 56, cpp_mico_clock_7x7, 7, 7, WHITE);
    iconLine -= 9;
  }
}

void screenPrintAt (const char* msg1, int textsize, int left, int top, bool clear) {
  if (clear) display.clearDisplay();
  display.setTextSize(textsize);
  display.setTextColor(WHITE, BLACK);
  display.setCursor(left, top);
  display.print(msg1);
  display.display();
}

void stopAlert (const char *msg1, const char *msg2, int ontime, int offtime) {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(WHITE);
  display.setCursor(0, 0);
  display.print(msg1);
  display.setCursor(0, 22);
  display.print(msg2);
  display.display();
  while (1) {
    digitalWrite(HEATER_LIGHT_OUT, HIGH);
    delay(ontime);
    digitalWrite(HEATER_LIGHT_OUT, LOW);
    delay(offtime);
  }
}

void wakeOLED() {

  if (!oledReady)
    return;

  if (oledSleeping) {
    //display.ssd1306_command(SSD1306_DISPLAYON); //Use with SSD1306 displays
    display.oled_command(SH110X_DISPLAYON); //Use with SH110x displays
    oledSleeping = false;
    debugln("OLED woke up");
  }
  lastOledActivity = millis();
}

// =====================================
// DATE AND CLOCK
// =====================================

void loadTimeFromRTC() {

  if (!rtcReady)
    return;

  // Dont use time from RTC without power
  if (rtc.lostPower()) {
    debugln("DS3231 have lost track of time :-)");
    return;
  }
  DateTime rtcTime = rtc.now();
  uint32_t unixTime = rtcTime.unixtime();

  // simple control of valid time
  if (unixTime < 1700000000UL)
    return;

  struct timeval tv;
  tv.tv_sec = unixTime;
  tv.tv_usec = 0;
  settimeofday(&tv, nullptr);

  timeSource = TIME_RTC;
  debugln("System clock set from DS3231"
         );
}

void onNtpSync(struct timeval *tv) {
  // sync sanity control
  ntpSynchronized = true;
}

bool clockValid() {

  time_t now = time(nullptr);
  return now > 1700000000;
}

// =====================================================
// WEB SOCKET
// =====================================================

void webSocketEvent(byte num, WStype_t type, uint8_t *payload, size_t length) {
  switch (type) {  // switch on the type of information received
    case WStype_DISCONNECTED:
      debugln("Client " + String(num) + " disconnected");
      break;
    case WStype_CONNECTED:
      // send full set of vals to new client
      debugln("Client " + String(num) + " connected");
      debugln("Sending values to client " + String(num));
      send_welcome();

      break;
    case WStype_TEXT:  // if a client has sent data, then type == WStype_TEXT
      JsonDocument doc;
      DeserializationError error = deserializeJson(doc, payload);
      if (error) {
        debug(F("deserializeJson() failed: "));
        debugln(error.f_str());
        return;
      } else {
        // JSON string was received correctly, so information can be retrieved:
        const char *l_type = doc["type"];
        if (String(l_type) == "SAVE") {
          // saving wifi credentials received from web client
          String l_ssid = doc["ssid"];
          String l_pswd = doc["pswd"];
          //listDir(LittleFS, "/", 0);
          //debugln("");
          deleteFile(LittleFS, wifi_prefs);
          File file = LittleFS.open(wifi_prefs, FILE_WRITE);
          if (!file) {
            debugln(F("Failed to create file"));
            sendJson("file", String("file_0"));  // Failed to save preferences!
          } else {
            JsonDocument doc_fw;
            doc_fw["essid"] = l_ssid;
            doc_fw["epswd"] = l_pswd;
            if (serializeJson(doc_fw, file) == 0) {
              debugln(F("Failed to write to file"));
              sendJson("file", String("file_1"));  // Failed to write to preference file!
            } else {
              debugln(F("Preferences saved"));
              sendJson("file", String("file_2"));  // Preferences saved.
            }
            file.close();
          }
          readFile(LittleFS, wifi_prefs);
          //debugln("");
          //listDir(LittleFS, "/", 0);
        }
        if (String(l_type) == "DELETE") {
          // deleting wifi credentials file from LittleFS flash memory
          //listDir(LittleFS, "/", 0);
          //debugln("");
          deleteFile(LittleFS, wifi_prefs);
          File file = LittleFS.open(wifi_prefs);
          if (!file) {
            sendJson("file", String("file_3"));  //Could not delete preference file!
          } else {
            sendJson("file", String("file_4"));  // Preferences deleted.
            file.close();
          }
          //debugln("");
          //listDir(LittleFS, "/", 0);
        }
        if (String(l_type) == "SCAN") {
          // scanning for local wifi networks and broadcasting a list (upon request)
          int n = WiFi.scanNetworks();
          String jsonString = "";
          JsonDocument doc;
          JsonObject object = doc.to<JsonObject>();
          object["type"] = "scan";
          JsonArray value = object["value"].to<JsonArray>();
          for (int i = 0; i < n; i++) {
            value.add(WiFi.SSID(i));
          }
          serializeJson(doc, jsonString);
          webSocket.broadcastTXT(jsonString);
        }
        if (String(l_type) == "CURRENT") {
          // broadcasting information about current WiFi (upon request)
          //debugln("Received CURRENT");
          String jsonString = "";
          JsonDocument doc;
          JsonObject object = doc.to<JsonObject>();
          object["type"] = "current";
          JsonArray value = object["value"].to<JsonArray>();
          if (WiFi.status() == WL_CONNECTED) {
            value.add(WiFi.SSID());
            value.add(WiFi.localIP());
          } else {
            value.add(assid);
            value.add(WiFi.softAPIP());
          }
          File file = LittleFS.open(wifi_prefs);
          JsonDocument doc_fr;
          DeserializationError error = deserializeJson(doc_fr, file);
          if (error) {
            value.add(String("0"));
            value.add(String("0"));
            debugln("Failed to load WiFi prefs file.");
          } else {
            value.add(String(doc_fr["essid"]));
            value.add(String(doc_fr["epswd"])); //SECURITY comment out this line to not show password in setup.
          }
          file.close();
          serializeJson(doc, jsonString);      // convert JSON object to string
          webSocket.broadcastTXT(jsonString);  // send JSON string to all clients
        }
        if (String(l_type) == "CHANGE") {
          if (doc["max"] && doc["swing"]) {
            int l_max = doc["max"];
            int l_swing = doc["swing"];
            MaxValue = l_max;
            SwingValue = l_swing;

            if (Active == 0) {
              //only save if thermostat are inactive
              preferences.begin("settings", false);
              preferences.putUChar("maxvalue", MaxValue);
              preferences.putUChar("swingvalue", SwingValue);
              preferences.end();
            }
          }
          adjustHasChanged = true;
          String jsonString = "";
          JsonDocument doc;
          JsonObject object = doc.to<JsonObject>();
          object["type"] = "change";
          JsonArray value = object["value"].to<JsonArray>();
          value.add(MaxValue);
          value.add(SwingValue);
          serializeJson(doc, jsonString);      // convert JSON object to string
          webSocket.broadcastTXT(jsonString);  // send JSON string to all clients
        }
        if (String(l_type) == "SETTINGS") {

          int l_fahr = doc["fahr"];
          int l_step = doc["step"];
          int l_cync = doc["sync"];
          int l_auto = doc["auto"];
          int l_rept = doc["rept"];
          int l_lock = doc["lock"];
          int l_wifi = doc["wifi"];
          int l_clock = doc["clock"];
          HeatSteps = l_step;      // number of steps in heater setting
          SyncHeat = l_cync;        //  0 or 1 - Synchronize heater steps on start up?
          Fahrenheit = l_fahr;        // 0 or 1 - use Fahrenheit?
          AutoStep = l_auto;        // 0 or 1 - automatic heater steps?
          RepeatSignal = l_rept;     // 0 or 1 - false use repeat radio signal periodically?
          KeyLock = l_lock;          // 0 or 1 - false lock temperature and swing adjustment buttons?
          NoWifi = l_wifi;           // 0 or 1 Not connect to wifi
          SyncClock = l_clock;        // 0 or 1 Sync clock to NTP

          preferences.begin("settings", false);
          preferences.putUChar("fahrenheit", Fahrenheit);
          preferences.putUChar("heatsteps", HeatSteps);
          preferences.putUChar("syncheat", SyncHeat);
          preferences.putUChar("autostep", AutoStep);
          preferences.putUChar("repeatsignal", RepeatSignal);
          preferences.putUChar("keylock", KeyLock);
          preferences.putUChar("nowifi", NoWifi);
          preferences.putUChar("syncclock", SyncClock);
          preferences.end();
          adjustHasChanged = true;


          preferences.begin("settings", true);
          if (preferences.isKey("heatsteps") && preferences.isKey("syncheat")
              && preferences.isKey("fahrenheit") && preferences.isKey("autostep")
              && preferences.isKey("repeatsignal") && preferences.isKey("keylock")
              && preferences.isKey("nowifi") && preferences.isKey("syncclock")) {
            Fahrenheit = preferences.getUChar("fahrenheit");
            HeatSteps = preferences.getUChar("heatsteps");
            SyncHeat = preferences.getUChar("syncheat");
            AutoStep = preferences.getUChar("autostep");
            RepeatSignal = preferences.getUChar("repeatsignal");
            KeyLock = preferences.getUChar("keylock");
            NoWifi = preferences.getUChar("nowifi");
            SyncClock = preferences.getUChar("syncclock");
          }
          preferences.end();
          String jsonString = "";
          JsonDocument doc;
          JsonObject object = doc.to<JsonObject>();
          object["type"] = "settings";
          JsonArray value = object["value"].to<JsonArray>();
          value.add(HeatSteps);
          value.add(Fahrenheit);
          value.add(SyncHeat);
          value.add(AutoStep);
          value.add(RepeatSignal);
          value.add(KeyLock);
          value.add(NoWifi);
          value.add(SyncClock);
          serializeJson(doc, jsonString);      // convert JSON object to string
          webSocket.broadcastTXT(jsonString);  // send JSON string to all clients
        }
        if (String(l_type) == "CALIB") {
        
          float l_temp = doc["calib"];
          int l_reset = doc["reset"];
          float rawTemp;
          preferences.begin("settings", false);
          if (Fahrenheit == 1) {
            if (l_reset == 1) {
              tempCorrectF = 0;
              preferences.remove("tempcorrectf");
              sendJson("file", String("file_2"));
            }
            else {
              rawTemp = aht.temperatureF();
              tempCorrectF = l_temp - rawTemp;
              if (!preferences.putFloat("tempcorrectf", tempCorrectF)) {
                sendJson("file", String("file_0"));
              } else {
                sendJson("file", String("file_2"));
              }
            }
          } 
          else {
            if (l_reset == 1) {
              tempCorrect = 0;
              preferences.remove("tempcorrect");
              sendJson("file", String("file_2"));
            }
            else {
              rawTemp = aht.temperature();
              tempCorrect = l_temp - rawTemp;
              if (!preferences.putFloat("tempcorrect", tempCorrect)) {
                sendJson("file", String("file_0"));
              } else {
                sendJson("file", String("file_2"));
              }
            }
          }
          preferences.end();
        }
        if (String(l_type) == "TIMEZONE") {
          if (String l_tz = doc["tz"]) {
            posixTimezone = l_tz;

            preferences.begin("settings", false);
            if (!preferences.putString("timezone", posixTimezone)) {
              sendJson("file", String("file_8"));
            } else {
              sendJson("file", String("file_6"));
            }
            preferences.end();

            configTzTime(
              posixTimezone.c_str(),
              "pool.ntp.org",
              "time.google.com"
            );
            adjustHasChanged = true;
          } else {
            sendJson("file", String("file_8"));
          }
        }
        if (String(l_type) == "TIME") {
          if (const char * isoDate = doc["datetime"]) {
            DateTime dt(isoDate);

            if (dt.isValid()) {
              rtc.adjust(DateTime(dt));
              sendJson("file", String("file_5"));
            } else {
              debugln("Invalid date or time");
              sendJson("file", String("file_7"));
            }
          } else {
            sendJson("file", String("file_7"));
          }
        }
        if (String(l_type) == "CLONE") {

          receiver.enableReceive(RF_RX_PIN);
          receiveCodes = 1;
          debugln("Listening for 433 MHz codes...");
        }
        if (String(l_type) == "CODES") {

          int l_value = doc["value"];
          if (l_value == 1) {
            if (receivedCodes[0] != 0 && receivedCodes[1] != 0
                && receivedCodes[2] != 0 && receivedCodes[3] != 0) {

              //replace codes in work memory
              if (memcpy(storedCodes, receivedCodes, sizeof(receivedCodes))) 
                debugln("New codes overwrite old ones.");

              preferences.begin("settings", false);
              preferences.putUInt("start", receivedCodes[0]);
              preferences.putUInt("stop", receivedCodes[1]);
              preferences.putUInt("up", receivedCodes[2]);
              preferences.putUInt("down", receivedCodes[3]);
              preferences.end();
            }
          }
          receivedCodes[0] = 0;
          receivedCodes[1] = 0;
          receivedCodes[2] = 0;
          receivedCodes[3] = 0;
          receiveCodes = 0;
          receivedNo = 0;
          lastReceivedValue = 0;

          String l_message =
            "<pre>START:&nbsp;" + String(storedCodes[0])
            + "<br>STOP:&nbsp;&nbsp;" + String(storedCodes[1])
            + "<br>UP:&nbsp;&nbsp;&nbsp;&nbsp;" + String(storedCodes[2])
            + "<br>DOWN:&nbsp;&nbsp;" + String(storedCodes[3]) + "</pre>";

          sendJson("message", l_message);
        }
        if (String(l_type) == "ON") {
          const char *l_value = doc["value"];
          Active = 1;
          adjustHasChanged = true;
          updateWeb();
        }
        if (String(l_type) == "OFF") {
          const char *l_value = doc["value"];
          Active = 0;
          adjustHasChanged = true;
          updateWeb();
        }
        if (String(l_type) == "EMERGENCY") {

          send_radio(STOP, 15);
          Quarantine = 1;
          lastSignal = 0;
          lastQuarantine = millis();
          lastTimestamp = doTimestamp();
          Active = 0;
          Heating = 3;
          adjustHasChanged = true;
        }
        if (String(l_type) == "CONTROL") {

          const char *l_value = doc["value"];
          String s_value = doc["value"];

          if (Quarantine == 0 && (s_value == "START")) {
            send_radio(0, 1);
            Quarantine = 1;
            lastQuarantine = millis();
          }
          if (Quarantine == 0 && (s_value == "STOP")) {
            send_radio(1, 1);
            Quarantine = 1;
            lastQuarantine = millis();
          }
          if (s_value == "UP" || s_value == "DOWN") {
            if (s_value == "UP") {
              //send_radio(2, 1) // is now handled by CheckStatus();
              HeatSet = HeatSet + 1;
              if (HeatSet > HeatSteps)
                HeatSet = HeatSteps;
            }
            if (s_value == "DOWN") {
              //send_radio(3, 1) // is now handled by CheckStatus();
              HeatSet = HeatSet - 1;
              if (HeatSet < 1)
                HeatSet = 1;
            }
            if (Active == 0) {
              preferences.begin("settings", false);
              preferences.putUChar("heatset", HeatSet);
              preferences.end();
            }
            sendJson("control", String(HeatSet));
          }
        }
        if (String(l_type) == "TEST") {

          if (receivedCodes[0] != 0 && receivedCodes[1] != 0
              && receivedCodes[2] != 0 && receivedCodes[3] != 0) {

            String s_value = doc["value"];
            if (s_value == "START") {
              send_test(0, 1);
            }
            if (s_value == "STOP") {
              send_test(1, 1);
            }
            if (s_value == "UP") {
              send_test(2, 1);
            }
            if (s_value == "DOWN") {
              send_test(3, 1);
            }
          } else {
            debugln(F("New code(s) missing while testing..."));
          }
        }
        if (String(l_type) == "RESTART") {
          if (Quarantine == 1)
            return;
          //if (Active == 1)
            //return;
            // we allow restart while heater is running
          soft_reset();
        }
      }
      break;
  }
}

// =====================================================
// WEBSOCKET JSON HELPERS
// =====================================================

// Simple function to send single value to the web clients
void sendJson(String l_type, String l_value) {
  String jsonString = "";
  JsonDocument doc;
  JsonObject object = doc.to<JsonObject>();
  object["type"] = l_type;
  object["value"] = l_value;
  serializeJson(doc, jsonString);
  webSocket.broadcastTXT(jsonString);
}
// Simple function to send array to the web clients
void sendJsonArray(String l_type, String l_array_values[], int a_length) {
  String jsonString = "";
  //const size_t CAPACITY = JSON_ARRAY_SIZE(l_length) + 100;
  JsonDocument doc;
  JsonObject object = doc.to<JsonObject>();
  object["type"] = l_type;
  JsonArray value = object["value"].to<JsonArray>();
  for (int i = 0; i < a_length; i++) {
    value.add(l_array_values[i]);
  }
  serializeJson(doc, jsonString);
  webSocket.broadcastTXT(jsonString);
}

// =====================================================
// FILE SYSTEM (LittleFS)
// =====================================================

// readWifiPrefs only for fetching WiFi credetials from prefs file
void readWifiPrefs(fs::FS &fs, const char *path) {
  File config = fs.open(path);
  JsonDocument doc_fr;
  DeserializationError error = deserializeJson(doc_fr, config);
  if (error) {
    debugln(F("Failed to read file, using default configuration"));
  } else {
    debugln(F("Loaded configuration from file..."));
    cssid = String(doc_fr["essid"]);
    cpassword = String(doc_fr["epswd"]);
  }
  config.close();
}

// read restore-file after software reset
void readReset(fs::FS &fs, const char *path) {

  // For future use, to enable restart of thermostat while active
  File restore = fs.open(path);
  JsonDocument doc_fr;
  DeserializationError error = deserializeJson(doc_fr, restore);
  if (error) {
    debugln(F("Failed to read saved state, using default settings"));
  } else {
    debug(F("Loaded saved state... "));

    if (String acti = String(doc_fr["acti"]))
      Active = acti.toInt();
    if (String heat = String(doc_fr["heat"]))
      Heating = heat.toInt();
    if (String last = String(doc_fr["last"]))
      lastTimestamp = last;
    String temp = String(doc_fr["temp"]);
    if (temp.toFloat())
      temperature = temp.toFloat();
    if (String hset = String(doc_fr["hset"]))
      HeatSet = hset.toInt();
    if (String curh = String(doc_fr["curh"]))
      CurrentHeat = curh.toInt();
  }
  restore.close();
  deleteFile(LittleFS, temp_file);
  if (Heating == 2) // turn on light again after restart
    digitalWrite(HEATER_LIGHT_OUT, HIGH);
}

// Read all preferences into program variables
void readAllPrefs() {

  preferences.begin("settings", false);
  if (preferences.isKey("maxvalue")) {
    MaxValue = preferences.getUChar("maxvalue");
  }
  if (preferences.isKey("swingvalue")) {
    SwingValue = preferences.getUChar("swingvalue");
  }
  if (preferences.isKey("fahrenheit")) {
    Fahrenheit = preferences.getUChar("fahrenheit");
  }
  if (preferences.isKey("heatsteps")) {
    HeatSteps = preferences.getUChar("heatsteps");
  }
  if (preferences.isKey("heatset")) {
    HeatSet = preferences.getUChar("heatset");
  }
  if (preferences.isKey("syncheat")) {
    SyncHeat = preferences.getUChar("syncheat");
  }
  if (preferences.isKey("autostep")) {
    AutoStep = preferences.getUChar("autostep");
  }
  if (preferences.isKey("repeatsignal")) {
    RepeatSignal = preferences.getUChar("repeatsignal");
  }
  if (preferences.isKey("keylock")) {
    KeyLock = preferences.getUChar("keylock");
  }
  if (preferences.isKey("nowifi")) {
    NoWifi = preferences.getUChar("nowifi");
  }
  if (preferences.isKey("syncclock")) {
    SyncClock = preferences.getUChar("syncclock");
  }
  if (preferences.isKey("currentscale")) {
    CurrentScale = preferences.getUChar("currentscale");
  }
  if (preferences.isKey("tempcorrect")) {
    tempCorrect = preferences.getFloat("tempcorrect");
  }
  if (preferences.isKey("tempcorrectf")) {
    tempCorrectF = preferences.getFloat("tempcorrectf");
  }
  if (preferences.isKey("timezone")) {
    posixTimezone = preferences.getString("timezone", defaultTimezone);
  }
  if (preferences.isKey("start")) {
    storedCodes[0] = preferences.getUInt("start");
  }
  if (preferences.isKey("stop")) {
    storedCodes[1] = preferences.getUInt("stop");
  }
  if (preferences.isKey("up")) {
    storedCodes[2] = preferences.getUInt("up");
  }
  if (preferences.isKey("down")) {
    storedCodes[3] = preferences.getUInt("down");
  }
  preferences.end();
}

/* LittleFS file handeling */
/* filesystem operators.
  USAGE:
  listDir(LittleFS, "/", 0);
  readFile(LittleFS, "/hello.txt");
  deleteFile(LittleFS, "/foo.txt");
*/

void listDir(fs::FS &fs, const char * dirname, uint8_t levels) {
  debugf("Listing directory: %s\r\n", dirname);

  File root = fs.open(dirname);
  if (!root) {
    debugln("- failed to open directory");
    return;
  }
  if (!root.isDirectory()) {
    debugln(" - not a directory");
    return;
  }

  File file = root.openNextFile();
  while (file) {
    if (file.isDirectory()) {
      debug("  DIR : ");
      debugln(file.name());
      if (levels) {
        listDir(fs, file.path(), levels - 1);
      }
    } else {
      debug("  FILE: ");
      debug(file.name());
      debug("\tSIZE: ");
      debugln(file.size());
    }
    file = root.openNextFile();
  }
}

void readFile(fs::FS &fs, const char * path) {
  debugf("Reading file: %s\r\n", path);

  File file = fs.open(path);
  if (!file || file.isDirectory()) {
    debugln("- failed to open file for reading");
    return;
  }

  debugln("- read from file:");
  while (file.available()) {
    Serial.write(file.read());
  }
  file.close();
}

void deleteFile(fs::FS &fs, const char * path) {
  debugf("Deleting file: %s\r\n", path);
  if (fs.remove(path)) {
    debugln("- file deleted");
  } else {
    debugln("- delete failed");
  }
}

//EOF
