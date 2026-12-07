//  The display used in this project is made by Waveshare: https://waveshare.com
//
//
//  in Arduino IDE, the board type is ESP32S3 Dev Module
//  and you *must* set these parameters below from the Tools menu in Arduino IDE
//  before compiling and downloading to the display or it won't work.
//
//         must set board: "ESP32S3 Dev Module"
//         USB CDC On Boot: "Enabled"
//         Flash Mode: "QIO 80Mhz"
//         Flash Size: "16MB (128Mb)"
//         Partition Scheme "16M Flash (3MB APP/9.9MB FATFS)"
//         PSRAM: "OPI PSRAM"
//
//  Check the settings in the Settings.ino file for your configuration.
//  **** if the display is currently sleeping, you can immediately come out of deep sleep with the left button on the display
//  **** if the display is currently simply powered off completely, the normal middle button will power up the display
//
#include "types.h"
#include <BLEDevice.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <Adafruit_GFX.h>
#include <Fonts/FreeSerif9pt7b.h>
#include <Fonts/FreeSerif12pt7b.h>
#include <Fonts/FreeSerifBoldItalic9pt7b.h>
#include <Fonts/font.h>
#include <Fonts/secfont.h>
#include <ESP32Time.h>  // by fbiego, 2.0.6 or later
#include "display_bsp.h"
#include <Wire.h>
#include "SD_MMC.h"
#include "PCF85063A-SOLDERED.h"
#include <TinyGPS++.h>  // Library TinyGPSPlus by Mikal Hart 13.0.0, or later
#include "esp_sleep.h"
#include "driver/rtc_io.h"

#define RTC_SDA_PIN 13  // Shared I2C bus for PCF85063A RTC & onboard SHTC3 sensor
#define RTC_SCL_PIN 14
#define SHTC3_I2C_ADDR 0x70

PCF85063A hwRtc;
unsigned long lastHwRtcSyncMs = 0;

// Onboard SHTC3 Temp/Humidity State (polled only when viewing rtcClock.ino)
const unsigned long SHTC3_READ_INTERVAL_MS = 30000UL;
float shtc3TempC = 0.0f;
float shtc3Humidity = 0.0f;
bool shtc3HasValidReading = false;
unsigned long lastShtc3ReadMs = 0;

// RTC Sync Source Tracking for UI Status Indicator
enum RtcSyncSource {
  RTC_SRC_HW = 0,
  RTC_SRC_BLE,
  RTC_SRC_GPS
};
volatile uint8_t rtcSyncSource = RTC_SRC_HW;

// Forward declarations for sketch tabs & helpers
void loadSettings();
void initHardwareRTC();
void processSerialCommands();
void updateSHTC3(bool forceRead = false);
void initGPS();
void updateGPS();
void mainDisplay();
void skyView();
void gpsInformation();
void flightProfile();
void sondeList();
void rtcClock();

// Forward declarations for sdStorage.ino
void initSDCard();
void loadSettingsFromSD();
void saveDefaultSettingsToSD();
void saveStateToSD();
void appendFlightLogCSV(const DisplayTelemetry& d);
void clearSondeHistory();


extern bool sdCardReady;
extern bool sdSettingsLoaded;
extern volatile bool sdSavePending;
extern unsigned long lastSdStateSaveMs;

// ==========================================
// 0. RLCD Hardware, Canvas & Button Setup
// ==========================================
#define RLCD_MOSI 12
#define RLCD_SCK 11
#define RLCD_DC 5
#define RLCD_CS 40
#define RLCD_RST 41
#define RLCD_W 400
#define RLCD_H 300

const int buttonPin = 18;
const unsigned long BUTTON_DEBOUNCE_MS = 250;
const char* versionName = "1.01";

enum DisplayPage {
  PAGE_PRIMARY = 0,
  PAGE_MAIN_DISPLAY,
  PAGE_SKY_VIEW,
  PAGE_GPS_INFO,
  PAGE_FLIGHT_PROFILE,
  PAGE_SONDE_LIST,
  PAGE_RTC_CLOCK,
  PAGE_COUNT
};

// Page visibility toggles & default startup page (populated by loadSettings() in Settings.ino)
bool enablePagePrimary = true;
bool enablePageMainDisplay = true;
bool enablePageSkyView = true;
bool enablePageGpsInfo = true;
bool enablePageFlightProfile = true;
bool enablePageSondeList = true;
bool enablePageRtcClock = true;
uint8_t defaultPage = PAGE_PRIMARY;

bool isPageEnabled(uint8_t page) {
  switch (page) {
    case PAGE_PRIMARY: return enablePagePrimary;
    case PAGE_MAIN_DISPLAY: return enablePageMainDisplay;
    case PAGE_SKY_VIEW: return enablePageSkyView;
    case PAGE_GPS_INFO: return enablePageGpsInfo;
    case PAGE_FLIGHT_PROFILE: return enablePageFlightProfile;
    case PAGE_SONDE_LIST: return enablePageSondeList;
    case PAGE_RTC_CLOCK: return enablePageRtcClock;
    default: return false;
  }
}

uint8_t getFirstEnabledPage() {
  for (uint8_t i = 0; i < PAGE_COUNT; i++) {
    if (isPageEnabled(i)) return i;
  }
  enablePagePrimary = true;  // Safety fallback if user disabled all pages
  return PAGE_PRIMARY;
}

uint8_t getNextEnabledPage(uint8_t current) {
  for (uint8_t step = 1; step <= PAGE_COUNT; step++) {
    uint8_t candidate = (current + step) % PAGE_COUNT;
    if (isPageEnabled(candidate)) {
      return candidate;
    }
  }
  return getFirstEnabledPage();
}

uint8_t getActivePageCount() {
  uint8_t count = 0;
  for (uint8_t i = 0; i < PAGE_COUNT; i++) {
    if (isPageEnabled(i)) count++;
  }
  return (count > 0) ? count : 1;
}

uint8_t getActivePageIndex(uint8_t page) {
  uint8_t idx = 0;
  for (uint8_t i = 0; i <= page && i < PAGE_COUNT; i++) {
    if (isPageEnabled(i)) idx++;
  }
  return (idx > 0) ? idx : 1;
}

// Preserved across deep sleep cycles (must be declared AFTER enum DisplayPage)
RTC_DATA_ATTR uint8_t rtcSavedPage = PAGE_PRIMARY;
RTC_DATA_ATTR bool rtcWasTimerSleep = false;
RTC_DATA_ATTR uint16_t rtcWakeCount = 0;


volatile uint8_t currentPage = PAGE_PRIMARY;
volatile unsigned long lastButtonIsrMs = 0;
unsigned long buttonHoldStartMs = 0;
bool buttonHoldHandled = false;
bool targetLocked = false;
char lockedCallsign[9] = { 0 };

void cycleLockedSondeTarget();

volatile bool screenDirty = true;

DisplayPort RlcdPort(RLCD_MOSI, RLCD_SCK, RLCD_DC, RLCD_CS, RLCD_RST, RLCD_W, RLCD_H);
GFXcanvas1 canvas(RLCD_W, RLCD_H);
ESP32Time rtc(0);

// GPS Objects & Settings (populated by loadSettings() in Settings.ino)
TinyGPSPlus gps;
HardwareSerial gpsSerial(2);
int gpsInstalled = 0;
uint32_t gpsBaud = 38400;
int gpsRxPin = 2;
int gpsTxPin = 3;
int gpsPowerPin = 1;  // GPIO 1 P-Channel MOSFET gate (-1 if not used, LOW = ON, HIGH = OFF)

// ==========================================
// 0a. Calendar & Hardware RTC Sync Helpers
// ==========================================
uint8_t getDaysInMonth(int month, int year) {
  switch (month) {
    case 1:
    case 3:
    case 5:
    case 7:
    case 8:
    case 10:
    case 12:
      return 31;
    case 4:
    case 6:
    case 9:
    case 11:
      return 30;
    case 2:
      {
        bool isLeap = ((year % 4 == 0) && (year % 100 != 0)) || (year % 400 == 0);
        return isLeap ? 29 : 28;
      }
    default:
      return 31;
  }
}

uint8_t calcDayOfWeek(int day, int month, int year) {
  // Sakamoto's algorithm: returns 0 = Sunday .. 6 = Saturday
  static const int t[] = { 0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4 };
  if (month < 3) year -= 1;
  return (uint8_t)((year + year / 4 - year / 100 + year / 400 + t[month - 1] + day) % 7);
}

void writeFullDateTimeToHwRtc(int second, int minute, int hour, int day, int month, int year) {
  uint8_t dow = calcDayOfWeek(day, month, year);
  hwRtc.setDate(dow, (uint8_t)day, (uint8_t)month, (uint16_t)year);
  hwRtc.setTime((uint8_t)hour, (uint8_t)minute, (uint8_t)second);
}

// Updates ESP32Time & PCF85063A from local HH:MM:SS while detecting midnight date rollover
void applyLocalTimeWithRollover(uint8_t newSecond, uint8_t newMinute, int newLocalHour, unsigned long nowMs) {
  int prevHour = rtc.getHour(true);
  int day = rtc.getDay();
  int month = rtc.getMonth() + 1;
  int year = rtc.getYear();

  if (year < 2025) {
    year = 2026;
    month = 1;
    day = 1;
  }

  // Detect forward midnight rollover (e.g., 23:xx -> 00:xx or 01:xx)
  if (prevHour >= 20 && newLocalHour <= 3) {
    day++;
    uint8_t maxDays = getDaysInMonth(month, year);
    if (day > maxDays) {
      day = 1;
      month++;
      if (month > 12) {
        month = 1;
        year++;
      }
    }
    Serial.printf("Midnight rollover detected -> Date advanced to %04d-%02d-%02d\n", year, month, day);
  }

  rtc.setTime(newSecond, newMinute, newLocalHour, day, month, year);

  if (lastHwRtcSyncMs == 0 || (nowMs - lastHwRtcSyncMs) >= 60000UL) {
    lastHwRtcSyncMs = nowMs;
    writeFullDateTimeToHwRtc(newSecond, newMinute, newLocalHour, day, month, year);
  }
}

void initHardwareRTC() {
  Wire.begin(RTC_SDA_PIN, RTC_SCL_PIN);
  hwRtc.begin();

  uint8_t curSec = hwRtc.getSecond();
  uint8_t curMin = hwRtc.getMinute();
  uint8_t curHour = hwRtc.getHour();
  uint8_t curDay = hwRtc.getDay();
  uint8_t curMonth = hwRtc.getMonth();
  uint16_t curYear = hwRtc.getYear();

  if (curYear < 2025 || curMonth < 1 || curMonth > 12 || curDay < 1 || curDay > 31) {
    curYear = 2026;
    curMonth = 1;
    curDay = 1;
  }

  rtc.setTime(curSec, curMin, curHour, curDay, curMonth, curYear);
  rtcSyncSource = RTC_SRC_HW;
  Serial.printf("RTC loaded from PCF85063A: %04u-%02u-%02u %02u:%02u:%02u\n",
                curYear, curMonth, curDay, curHour, curMin, curSec);
  Serial.println("Commands: 'SYNC RTC YYYY-MM-DD HH:MM:SS' | 'SAVE SETTINGS' | 'RELOAD SETTINGS'");
}

// ==========================================
// 0b. Serial Command Parser (SYNC RTC, SAVE/RELOAD/SHOW SETTINGS)
// ==========================================
extern int userUnits;
extern double userLatitude;
extern double userLongitude;
extern double userAlt;
extern int utcOffsetHours;
extern float magDev;
extern unsigned long retainCallsign;
extern unsigned long initialBootTimeout;
extern unsigned long deepSleepMode;
extern float movingSpeedThreshold;
extern int profileFullFlight;
extern float bleRtcMinMoveMeters;
extern unsigned long sdMaxHours;

char serialCmdBuf[64];
size_t serialCmdLen = 0;

void printActiveSettings() {
  const char* pageNames[] = {
    "PAGE_PRIMARY", "PAGE_MAIN_DISPLAY", "PAGE_SKY_VIEW",
    "PAGE_GPS_INFO", "PAGE_FLIGHT_PROFILE", "PAGE_SONDE_LIST", "PAGE_RTC_CLOCK"
  };

  Serial.println("==========================================");
  Serial.printf(" ACTIVE CONFIGURATION (v%s)\n", versionName);
  Serial.printf(" SD Card: %s | Source: %s\n",
                sdCardReady ? "MOUNTED" : "NOT MOUNTED",
                sdSettingsLoaded ? "/settings.txt (SD)" : "Settings.ino (Compiled)");
  Serial.println("------------------------------------------");
  Serial.printf(" userUnits             = %d (%s)\n", userUnits, (userUnits == 1) ? "Metric" : "Imperial");
  Serial.printf(" userLatitude          = %.6f\n", userLatitude);
  Serial.printf(" userLongitude         = %.6f\n", userLongitude);
  Serial.printf(" userAlt               = %.1f ft\n", userAlt);
  Serial.printf(" utcOffsetHours        = %d\n", utcOffsetHours);
  Serial.printf(" magDev                = %.2f deg\n", magDev);
  Serial.println("------------------------------------------");
  Serial.printf(" retainCallsign        = %lu min\n", retainCallsign);
  Serial.printf(" initialBootTimeout    = %lu min\n", initialBootTimeout);
  Serial.printf(" deepSleepMode         = %lu min\n", deepSleepMode);
  Serial.printf(" movingSpeedThreshold  = %.1f mph\n", movingSpeedThreshold);
  Serial.printf(" profileFullFlight     = %d\n", profileFullFlight);
  Serial.printf(" bleRtcMinMoveMeters   = %.1f m\n", bleRtcMinMoveMeters);
  Serial.println("------------------------------------------");
  Serial.printf(" enablePagePrimary       = %s\n", enablePagePrimary ? "true" : "false");
  Serial.printf(" enablePageMainDisplay   = %s\n", enablePageMainDisplay ? "true" : "false");
  Serial.printf(" enablePageSkyView       = %s\n", enablePageSkyView ? "true" : "false");
  Serial.printf(" enablePageGpsInfo       = %s\n", enablePageGpsInfo ? "true" : "false");
  Serial.printf(" enablePageFlightProfile = %s\n", enablePageFlightProfile ? "true" : "false");
  Serial.printf(" enablePageSondeList     = %s\n", enablePageSondeList ? "true" : "false");
  Serial.printf(" enablePageRtcClock      = %s\n", enablePageRtcClock ? "true" : "false");
  Serial.printf(" defaultPage             = %s\n",
                (defaultPage < PAGE_COUNT) ? pageNames[defaultPage] : "PAGE_PRIMARY");
  Serial.println("------------------------------------------");
  Serial.printf(" gpsInstalled          = %d\n", gpsInstalled);
  Serial.printf(" gpsBaud               = %lu\n", (unsigned long)gpsBaud);
  Serial.printf(" gpsRxPin              = %d\n", gpsRxPin);
  Serial.printf(" gpsTxPin              = %d\n", gpsTxPin);
  Serial.printf(" gpsPowerPin           = %d\n", gpsPowerPin);
  Serial.println("==========================================");
}

void handleSerialCommand(const char* cmd) {
  // Trim leading spaces
  while (*cmd == ' ' || *cmd == '\t') cmd++;
  if (*cmd == '\0') return;

  if (strncasecmp(cmd, "SYNC RTC", 8) == 0) {
    int year = 0, month = 0, day = 0, hour = 0, minute = 0, second = 0;
    const char* args = cmd + 8;
    int parsed = sscanf(args, " %d-%d-%d %d:%d:%d", &year, &month, &day, &hour, &minute, &second);

    if (parsed >= 5) {
      if (parsed == 5) second = 0;
      if (year >= 2025 && year <= 2099 &&
          month >= 1 && month <= 12 &&
          day >= 1 && day <= getDaysInMonth(month, year) &&
          hour >= 0 && hour <= 23 &&
          minute >= 0 && minute <= 59 &&
          second >= 0 && second <= 59) {
        rtc.setTime(second, minute, hour, day, month, year);
        writeFullDateTimeToHwRtc(second, minute, hour, day, month, year);
        lastHwRtcSyncMs = millis();
        rtcSyncSource = RTC_SRC_HW;
        screenDirty = true;
        Serial.printf("OK: RTC synced to %04d-%02d-%02d %02d:%02d:%02d (Saved to PCF85063A)\n",
                      year, month, day, hour, minute, second);
      } else {
        Serial.println("ERROR: Invalid date/time values. Use: SYNC RTC YYYY-MM-DD HH:MM:SS");
      }
    } else {
      Serial.printf("Current RTC: %04d-%02d-%02d %02d:%02d:%02d\n",
                    rtc.getYear(), rtc.getMonth() + 1, rtc.getDay(),
                    rtc.getHour(true), rtc.getMinute(), rtc.getSecond());
      Serial.println("Usage: SYNC RTC YYYY-MM-DD HH:MM:SS");
    }
  } else if (strcasecmp(cmd, "SAVE SETTINGS") == 0) {
    if (sdCardReady) {
      saveDefaultSettingsToSD();
      Serial.println("OK: Current configuration saved to /settings.txt on SD card.");
    } else {
      Serial.println("ERROR: No SD card mounted; cannot save /settings.txt.");
    }
  } else if (strcasecmp(cmd, "RELOAD SETTINGS") == 0) {
    if (gpsInstalled == 1) {
      gpsSerial.end();
    }
    loadSettings();
    // Re-mount SD_MMC so hot-swapped cards are cleanly detected before reading /settings.txt
    SD_MMC.end();
    initSDCard();
    sdMaxHours = retainCallsign * 60000UL;
    initGPS();
    if (!isPageEnabled(currentPage)) {
      currentPage = getFirstEnabledPage();
    }
    screenDirty = true;
    Serial.println("OK: Settings reloaded and applied.");
    printActiveSettings();
  } else if (strcasecmp(cmd, "SHOW SETTINGS") == 0) {
    printActiveSettings();
  } else {
    Serial.printf("Unknown command: '%s' (Available: SYNC RTC YYYY-MM-DD HH:MM:SS | SAVE SETTINGS | RELOAD SETTINGS | SHOW SETTINGS)\n", cmd);
  }
}

void processSerialCommands() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (serialCmdLen > 0) {
        serialCmdBuf[serialCmdLen] = '\0';
        handleSerialCommand(serialCmdBuf);
        serialCmdLen = 0;
      }
    } else if (serialCmdLen < (sizeof(serialCmdBuf) - 1)) {
      serialCmdBuf[serialCmdLen++] = c;
    }
  }
}
// ==========================================
// 0c. Onboard SHTC3 Temperature & Humidity Reader (I2C 0x70)
// ==========================================
uint8_t shtc3Crc8(const uint8_t* data, size_t len) {
  uint8_t crc = 0xFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; b++) {
      crc = (crc & 0x80) ? ((crc << 1) ^ 0x31) : (crc << 1);
    }
  }
  return crc;
}
void updateSHTC3(bool forceRead) {
  unsigned long now = millis();
  if (!forceRead && shtc3HasValidReading && (now - lastShtc3ReadMs) < SHTC3_READ_INTERVAL_MS) {
    return;
  }
  lastShtc3ReadMs = now;
  // 1. Wake up SHTC3 (0x3517)
  Wire.beginTransmission(SHTC3_I2C_ADDR);
  Wire.write(0x35);
  Wire.write(0x17);
  if (Wire.endTransmission() != 0) {
    return;
  }
  delayMicroseconds(500);
  // 2. Trigger normal mode measurement, T first, clock stretching disabled (0x7866)
  Wire.beginTransmission(SHTC3_I2C_ADDR);
  Wire.write(0x78);
  Wire.write(0x66);
  if (Wire.endTransmission() != 0) {
    return;
  }
  delay(15);  // Max measurement duration is 12.1 ms
  // 3. Read 6 bytes: [Temp MSB, Temp LSB, Temp CRC, Hum MSB, Hum LSB, Hum CRC]
  if (Wire.requestFrom((uint8_t)SHTC3_I2C_ADDR, (uint8_t)6) == 6) {
    uint8_t buf[6];
    for (int i = 0; i < 6; i++) {
      buf[i] = Wire.read();
    }
    if (shtc3Crc8(&buf[0], 2) == buf[2] && shtc3Crc8(&buf[3], 2) == buf[5]) {
      uint16_t rawT = ((uint16_t)buf[0] << 8) | buf[1];
      uint16_t rawRH = ((uint16_t)buf[3] << 8) | buf[4];
      shtc3TempC = -45.0f + 175.0f * ((float)rawT / 65535.0f);
      shtc3Humidity = 100.0f * ((float)rawRH / 65535.0f);
      if (shtc3Humidity < 0.0f) shtc3Humidity = 0.0f;
      if (shtc3Humidity > 100.0f) shtc3Humidity = 100.0f;
      shtc3HasValidReading = true;
    }
  }
  // 4. Put SHTC3 back into low-power sleep mode (0xB098)
  Wire.beginTransmission(SHTC3_I2C_ADDR);
  Wire.write(0xB0);
  Wire.write(0x98);
  Wire.endTransmission();
}
// ==========================================
// 1. Settings & Bridge Variables
// ==========================================
// Populated by loadSettings() in Settings.ino
int userUnits = 0;  // 0 = Imperial, 1 = Metric
double userLatitude = 0.0;
double userLongitude = 0.0;
double userAlt = 0.0;
int utcOffsetHours = -7;
float magDev = -12.57;
unsigned long retainCallsign = 120;                  // Minutes to retain sonde data after last packet
unsigned long initialBootTimeout = 5;                // Minutes to stay awake on boot/button wake if no packet heard yet
unsigned long deepSleepMode = 10;                    // Minutes to sleep between BLE checks (0 = off)
const int WAKE_BLE_SCAN_SEC = 12;                    // Seconds to listen for slow-mode (10s) beacons on wakeup
float movingSpeedThreshold = 5.0;                    // mph threshold for dual-needle compass on mainDisplay
int profileFullFlight = 1;                           // 1 = full-flight compression, 0 = rolling 120-sample window
float bleRtcMinMoveMeters = 15.0;                    // Minimum sonde movement (meters) over 1 min before BLE can sync RTC
const int BAT_ADC_PIN = 4;                           // GPIO 4 battery voltage divider
const float BAT_DIVIDER_RATIO = 3.0f;                // Waveshare RLCD 4.2 uses a 3:1 divider (200k / 100k)
const unsigned long BAT_READ_INTERVAL_MS = 30000UL;  // Read every 30 seconds
float v_bat = 0.0f;
unsigned long lastBatReadMs = 0;
int batteryToSegments(float v) {
  if (v >= 4.05) return 5;
  if (v >= 3.90) return 4;
  if (v >= 3.75) return 3;
  if (v >= 3.60) return 2;
  if (v >= 3.45) return 1;
  return 0;
}
void updateBatteryVoltage(bool forceRead = false) {
  unsigned long now = millis();
  if (!forceRead && lastBatReadMs != 0 && (now - lastBatReadMs) < BAT_READ_INTERVAL_MS) {
    return;
  }
  lastBatReadMs = now;
  // Average 8 calibrated millivolt samples to smooth out Wi-Fi/BLE RF noise
  uint32_t totalMv = 0;
  for (int i = 0; i < 8; i++) {
    totalMv += analogReadMilliVolts(BAT_ADC_PIN);
  }
  float pinMv = totalMv / 8.0f;
  float newVbat = (pinMv * BAT_DIVIDER_RATIO) / 1000.0f;
  // Trigger a redraw if the segment count changed or voltage shifted by >= 0.02V
  if (batteryToSegments(newVbat) != batteryToSegments(v_bat) || fabsf(newVbat - v_bat) >= 0.02f) {
    screenDirty = true;
  }
  v_bat = newVbat;
}
const int compassX = 95;
const int compassY = 120;
const int radius = 55;
// Sonde telemetry & tracking state
String mySerial = "NONE";
float freq = 404.80;
float bearing = 0.0;
float distanceToSonde = 0.0;
float elevAngle = 0.0;
float saveAltitude = 0.0;
float altitude = 0.0;
float minAltitude = 999999.0;
float maxAltitude = 0.0;
float vel_v = 0.0;
float speed = 0.0;
float vSpeed = 0.0;
float hSpeed = 0.0;
// SkyView navigation & wind state
float mySpeed = 0.0;
float sdSpeed = 3.0;
float windDirection = 0.0;
float courseToBalloon = 0.0;
float myBearing = 0.0;
int hr = 0;
int minn = 0;
int sec = 0;
unsigned long lastHeard = 0;
unsigned long packetCount = 0;
int resetSerial = 1;
unsigned long sdMaxHours = 3600000UL;
float sdBurst = -500.0;
float saveDistance = 0.0;
bool sdGpsInstalled = false;
bool GPSdataFlag = false;
// ==========================================
// 1b. GPS Initialization & Non-Blocking Update
// ==========================================
void initGPS() {
  sdGpsInstalled = (gpsInstalled == 1);
  GPSdataFlag = false;
  if (gpsInstalled == 1) {
    if (gpsPowerPin >= 0) {
      pinMode(gpsPowerPin, OUTPUT);
      digitalWrite(gpsPowerPin, LOW);  // LOW turns P-Channel MOSFET ON
      delay(100);
    }
    gpsSerial.begin(gpsBaud, SERIAL_8N1, gpsRxPin, gpsTxPin);
    Serial.printf("GPS initialized on Serial2 (RX:%d, TX:%d) @ %lu baud\n",
                  gpsRxPin, gpsTxPin, (unsigned long)gpsBaud);
  } else {
    if (gpsPowerPin >= 0) {
      pinMode(gpsPowerPin, OUTPUT);
      digitalWrite(gpsPowerPin, HIGH);  // Keep GPS powered off if disabled
    }
    Serial.println("GPS disabled in Settings (gpsInstalled = 0). Using fixed coordinates.");
  }
}
void updateGPS() {
  if (gpsInstalled != 1) {
    return;
  }
  while (gpsSerial.available() > 0) {
    gps.encode(gpsSerial.read());
  }
  // Override fixed coordinates when a valid GPS fix is active
  if (gps.location.isValid() && gps.location.age() < 5000) {
    userLatitude = gps.location.lat();
    userLongitude = gps.location.lng();
    if (gps.altitude.isValid()) {
      userAlt = gps.altitude.feet();
    }
    if (gps.speed.isValid()) {
      mySpeed = (float)gps.speed.mph();
    }
    if (gps.course.isValid()) {
      myBearing = (float)gps.course.deg();
    }
    GPSdataFlag = true;
  } else {
    GPSdataFlag = false;
  }
  // Sync RTC from GPS UTC time whenever a valid fix + valid time is active
  if (GPSdataFlag && gps.time.isValid() && gps.time.age() < 5000) {
    uint8_t hh = gps.time.hour();
    uint8_t mm = gps.time.minute();
    uint8_t ss = gps.time.second();
    int localHour = ((int)hh + utcOffsetHours + 24) % 24;
    int day = rtc.getDay();
    int month = rtc.getMonth() + 1;
    int year = rtc.getYear();
    if (gps.date.isValid() && gps.date.year() >= 2025) {
      day = gps.date.day();
      month = gps.date.month();
      year = gps.date.year();
    }
    rtc.setTime(ss, mm, localHour, day, month, year);
    rtcSyncSource = RTC_SRC_GPS;
    unsigned long now = millis();
    if (lastHwRtcSyncMs == 0 || (now - lastHwRtcSyncMs) >= 60000UL) {
      lastHwRtcSyncMs = now;
      writeFullDateTimeToHwRtc(ss, mm, localHour, day, month, year);
    }
  }
}
// ==========================================
// 2. Navigation Geometry Helper (Coords -> Sonde)
// ==========================================
void updateSondeGeometry(double rxLat, double rxLon, double rxAltFt,
                         double txLat, double txLon, double txAltFt) {
  const double DEG2RAD = PI / 180.0;
  const double RAD2DEG = 180.0 / PI;
  const double EARTH_RADIUS_M = 6371000.0;
  double lat1 = rxLat * DEG2RAD;
  double lat2 = txLat * DEG2RAD;
  double dLat = (txLat - rxLat) * DEG2RAD;
  double dLon = (txLon - rxLon) * DEG2RAD;
  // Haversine 2D ground distance
  double a = sin(dLat / 2.0) * sin(dLat / 2.0) + cos(lat1) * cos(lat2) * sin(dLon / 2.0) * sin(dLon / 2.0);
  double c = 2.0 * atan2(sqrt(a), sqrt(1.0 - a));
  double groundDistMeters = EARTH_RADIUS_M * c;
  double groundDistFeet = groundDistMeters * 3.28084;
  // Altitude delta in feet
  double dAltFeet = txAltFt - rxAltFt;
  // Use 3D slant distance when sonde altitude > 10,000 ft; revert to 2D ground distance <= 10,000 ft
  double effectiveDistFeet = groundDistFeet;
  if (txAltFt > 10000.0) {
    effectiveDistFeet = sqrt((groundDistFeet * groundDistFeet) + (dAltFeet * dAltFeet));
  }
  distanceToSonde = (float)(effectiveDistFeet / 5280.0);  // feet -> miles
  saveDistance = distanceToSonde;
  // Initial forward bearing (0-360 deg true)
  double y = sin(dLon) * cos(lat2);
  double x = cos(lat1) * sin(lat2) - sin(lat1) * cos(lat2) * cos(dLon);
  double brng = atan2(y, x) * RAD2DEG;
  if (brng < 0.0) brng += 360.0;
  bearing = (float)brng;
  courseToBalloon = (float)brng;
  // Elevation angle above horizon (always uses 2D horizontal ground distance)
  if (groundDistFeet > 1.0) {
    elevAngle = (float)(atan2(dAltFeet, groundDistFeet) * RAD2DEG);
  } else {
    elevAngle = (dAltFeet >= 0.0) ? 90.0f : -90.0f;
  }
}
// ==========================================
// 3. Button Interrupt Handler (IRAM)
// ==========================================
void IRAM_ATTR onButtonPressISR() {
  unsigned long now = millis();
  if ((now - lastButtonIsrMs) >= BUTTON_DEBOUNCE_MS) {
    lastButtonIsrMs = now;
    currentPage = getNextEnabledPage(currentPage);
    screenDirty = true;
  }
}
// ==========================================
// 4. Timing & Tracking State
// ==========================================
const unsigned long SLOW_MODE_THRESHOLD_MS = 7000;
const unsigned long PACKET_LOSS_TIMEOUT_MS = 60000;
const unsigned long UI_REFRESH_INTERVAL_MS = 1000;
volatile unsigned long lastAnyPacketRxMs = 0;
volatile bool hasReceivedPacketSinceBoot = false;
bool packetLossActive = false;
unsigned long lastUiRefreshMs = 0;
portMUX_TYPE dataMux = portMUX_INITIALIZER_UNLOCKED;
DisplayTelemetry latestTelemetry;
const uint16_t TARGET_COMPANY_ID = 0x3027;
BLEScan* pBLEScan = nullptr;
const size_t MAX_TRACKED_SONDES = 8;
SondeHistory history[MAX_TRACKED_SONDES];
unsigned long getActiveTimeoutMs() {
  unsigned long timeoutMin = hasReceivedPacketSinceBoot ? retainCallsign : initialBootTimeout;
  return timeoutMin * 60000UL;
}
// ==========================================
// 5. Push GFXcanvas1 Buffer to RLCD
// ==========================================
void pushCanvasToRLCD(bool partial = false) {
  (void)partial;
  uint8_t* buf = canvas.getBuffer();
  const int rowBytes = (RLCD_W + 7) / 8;
  for (int y = 0; y < RLCD_H; y++) {
    int rowOffset = y * rowBytes;
    for (int x = 0; x < RLCD_W; x++) {
      bool isInk = (buf[rowOffset + (x >> 3)] & (0x80 >> (x & 7))) != 0;
      RlcdPort.RLCD_SetPixel(x, y, isInk ? ColorBlack : ColorWhite);
    }
  }
  RlcdPort.RLCD_Display();
}
// ==========================================
// 6. Primary Telemetry Page Renderer
// ==========================================
const char* getRtcSyncBadge() {
  switch (rtcSyncSource) {
    case RTC_SRC_GPS: return "RTC:GPS";
    case RTC_SRC_BLE: return "RTC:BLE";
    case RTC_SRC_HW:
    default: return "RTC:HW";
  }
}

void renderPrimaryPage(const DisplayTelemetry& d, unsigned long now, bool isLost, uint8_t pageNum) {
  bool isMetric = (userUnits == 1);
  canvas.fillScreen(0);
  canvas.setFont(NULL);
  canvas.setTextColor(1);
  canvas.setTextWrap(false);
  // --- Header Bar ---
  canvas.setTextSize(2);
  canvas.setCursor(10, 10);
  canvas.print("BLE RX (0x3027)");
  canvas.setTextSize(1);
  canvas.setCursor(268, 14);
  canvas.print(getRtcSyncBadge());
  canvas.setTextSize(2);
  canvas.setCursor(330, 10);
  canvas.printf("[%u/%u]", getActivePageIndex(pageNum), getActivePageCount());
  canvas.drawFastHLine(0, 34, RLCD_W, 1);
  canvas.drawFastHLine(0, 35, RLCD_W, 1);
  if (!d.hasData) {
    canvas.setTextSize(2);
    canvas.setCursor(20, 110);
    canvas.print("Scanning for 0x3027 beacons...");
    canvas.setCursor(20, 145);
    if (isLost) {
      canvas.print("Status: NO SIGNAL");
    } else {
      canvas.printf("Uptime: %lu s", now / 1000);
    }

    int nextRowY = 180;
    if (gpsInstalled == 1) {
      canvas.setCursor(20, nextRowY);
      canvas.print(GPSdataFlag ? "GPS: 3D FIX ACTIVE" : "GPS: SEARCHING...");
      nextRowY += 35;
    }

    if (deepSleepMode > 0 && !hasReceivedPacketSinceBoot && !isLost) {
      unsigned long timeoutMs = getActiveTimeoutMs();
      unsigned long elapsedMs = now - lastAnyPacketRxMs;
      unsigned long remSec = (elapsedMs < timeoutMs) ? ((timeoutMs - elapsedMs) / 1000UL) : 0;
      canvas.setCursor(20, nextRowY);
      if (remSec >= 60) {
        canvas.printf("Sleep in %lum %02lus", remSec / 60UL, remSec % 60UL);
      } else {
        canvas.printf("Sleep in %lus", remSec);
      }
    }

    canvas.drawFastHLine(0, 266, RLCD_W, 1);
    canvas.setCursor(10, 276);
    canvas.printf("v%s  BAT:%.2fV", versionName, v_bat);

    pushCanvasToRLCD(false);
    return;
  }

  // --- Callsign & Status Badge ---
  canvas.setTextSize(3);
  canvas.setCursor(10, 46);
  canvas.print(d.callsign);
  bool isStale = (now - d.rxMillis) >= PACKET_LOSS_TIMEOUT_MS;
  canvas.setTextSize(2);
  if (isLost) {
    canvas.fillRect(245, 44, 145, 26, 1);
    canvas.setTextColor(0);
    canvas.setCursor(254, 49);
    canvas.print("EXPIRED");
    canvas.setTextColor(1);
  } else if (isStale) {
    canvas.drawRect(255, 44, 135, 26, 1);
    canvas.setCursor(264, 49);
    canvas.print("LAST KNOWN");
  } else if (d.isSlowMode) {
    canvas.drawRect(255, 44, 135, 26, 1);
    canvas.setCursor(264, 49);
    canvas.print("SLOW >=7s");
  } else {
    canvas.drawRect(285, 44, 105, 26, 1);
    canvas.setCursor(295, 49);
    canvas.print("RX LIVE");
  }
  // --- UTC Timestamp & Cached / GPS Flag ---
  canvas.setTextSize(2);
  canvas.setCursor(10, 78);
  canvas.printf("UTC: %02u:%02u:%02u", d.hh, d.mm, d.ss);
  if (d.isRepeatPayload) {
    canvas.setCursor(210, 78);
    canvas.print("[CACHED]");
  } else if (GPSdataFlag) {
    canvas.setCursor(210, 78);
    canvas.print("[GPS FIX]");
  }
  canvas.setCursor(295, 78);
  canvas.printf("BAT:%.2fV", v_bat);
  canvas.drawFastHLine(0, 102, RLCD_W, 1);

  // --- Left Column: Coordinates & Altitude ---
  canvas.setTextSize(2);
  canvas.setCursor(10, 114);
  canvas.printf("LAT: %10.6f", d.lat);
  canvas.setCursor(10, 142);
  canvas.printf("LON: %10.6f", d.lon);
  canvas.setCursor(10, 170);
  if (isMetric) {
    canvas.printf("ALT: %lu m", (unsigned long)roundf(d.altFt * 0.3048f));
  } else {
    canvas.printf("ALT: %lu ft", (unsigned long)d.altFt);
  }

  // --- Right Column: 3D/2D Distance to Sonde (DSEG7_Classic_Bold_36) ---
  canvas.drawFastVLine(242, 102, 94, 1);
  canvas.setTextSize(2);
  canvas.setCursor(252, 110);
  canvas.print(isMetric ? "DIST (km)" : "DIST (mi)");

  updateSondeGeometry(userLatitude, userLongitude, userAlt, d.lat, d.lon, (double)d.altFt);
  float shownDist = isLost ? 0.0f : (isMetric ? (distanceToSonde * 1.60934f) : distanceToSonde);

  canvas.setFont(&DSEG7_Classic_Bold_36);
  canvas.setTextSize(1);
  canvas.setCursor(248, 178);
  canvas.printf("%.1f", shownDist);
  canvas.setFont(NULL);

  canvas.drawFastHLine(0, 196, RLCD_W, 1);
  // --- Speed, Heading & Vertical/Horizontal Velocities ---
  canvas.setTextSize(2);
  canvas.setCursor(10, 208);
  canvas.printf("SPD: %.2f", d.speed);
  canvas.setCursor(205, 208);
  canvas.printf("HDG: %.1f deg", d.heading);
  canvas.setCursor(10, 236);
  if (isMetric) {
    canvas.printf("Vv: %+.1f m/s", d.velV / 196.8504f);
    canvas.setCursor(205, 236);
    canvas.printf("Vh: %.1f m/s", d.velH / 196.8504f);
  } else {
    canvas.printf("Vv: %+.1f ft/m", d.velV);
    canvas.setCursor(205, 236);
    canvas.printf("Vh: %.1f ft/m", d.velH);
  }
  // --- Footer Bar ---
  canvas.drawFastHLine(0, 266, RLCD_W, 1);
  unsigned long ageSec = (now - d.rxMillis) / 1000;
  canvas.setCursor(10, 276);
  canvas.printf("RSSI:%ddBm  dt:%lums  Age:%lus", d.rssi, d.intervalMs, ageSec);
  pushCanvasToRLCD(false);
}



void syncBridgeVariables(const DisplayTelemetry& d, bool isLost) {
  if (!d.hasData || isLost) {
    resetSerial = 1;
    return;
  }
  resetSerial = 0;
  mySerial = String(d.callsign);
  hr = d.hh;
  minn = d.mm;
  sec = d.ss;
  lastHeard = d.rxMillis;
  saveAltitude = (float)d.altFt;
  altitude = (float)d.altFt;
  if (d.altFt < minAltitude) minAltitude = (float)d.altFt;
  if (d.altFt > maxAltitude) maxAltitude = (float)d.altFt;
  windDirection = (float)d.heading;
  vSpeed = (float)d.velV;
  hSpeed = (float)(d.velH * 0.0113636);
  vel_v = (float)(d.velV / 196.85);
  speed = (float)(hSpeed * 1.609);
  updateSondeGeometry(userLatitude, userLongitude, userAlt, d.lat, d.lon, (double)d.altFt);
}
void renderDisplay() {
  DisplayTelemetry d;
  portENTER_CRITICAL(&dataMux);
  d = latestTelemetry;
  portEXIT_CRITICAL(&dataMux);
  uint8_t page = currentPage;
  if (!isPageEnabled(page)) {
    page = getFirstEnabledPage();
    currentPage = page;
  }
  unsigned long now = millis();
  unsigned long activeTimeoutMs = getActiveTimeoutMs();
  bool isLost = (now - lastAnyPacketRxMs) >= activeTimeoutMs;
  syncBridgeVariables(d, isLost);
  switch (page) {
    case PAGE_PRIMARY:
      renderPrimaryPage(d, now, isLost, page);
      break;
    case PAGE_MAIN_DISPLAY:
      canvas.setTextSize(1);
      mainDisplay();
      break;
    case PAGE_SKY_VIEW:
      canvas.setTextSize(1);
      skyView();
      break;
    case PAGE_GPS_INFO:
      gpsInformation();
      break;
    case PAGE_FLIGHT_PROFILE:
      flightProfile();
      break;
    case PAGE_SONDE_LIST:
      sondeList();
      break;
    case PAGE_RTC_CLOCK:
      rtcClock();
      break;
    default:
      renderPrimaryPage(d, now, isLost, PAGE_PRIMARY);
      break;
  }
}
// ==========================================
// 7. Deduplication & Per-Sonde Interval Tracking
// ==========================================
int evaluatePacket(const TelemetryPacket& pkt, uint32_t altFt, int rssi,
                   unsigned long& outIntervalMs, bool& outIsRepeatPayload) {
  unsigned long now = millis();
  int emptySlot = -1;
  int oldestSlot = 0;
  outIntervalMs = 0;
  outIsRepeatPayload = false;
  for (size_t i = 0; i < MAX_TRACKED_SONDES; i++) {
    if (history[i].active) {
      if (strncmp(history[i].callsign, pkt.callsign, 9) == 0) {
        bool sameData = (history[i].last_sec_of_day == pkt.sec_of_day) && (history[i].last_latitude == pkt.latitude) && (history[i].last_longitude == pkt.longitude);
        history[i].last_seen_ms = now;
        history[i].last_rssi = rssi;
        outIntervalMs = now - history[i].last_unique_rx_ms;
        bool isSlow = (outIntervalMs >= SLOW_MODE_THRESHOLD_MS);
        if (sameData && !isSlow) {
          return 0;
        }
        outIsRepeatPayload = sameData;
        history[i].last_sec_of_day = pkt.sec_of_day;
        history[i].last_latitude = pkt.latitude;
        history[i].last_longitude = pkt.longitude;
        history[i].last_alt_ft = altFt;
        history[i].packet_count++;
        history[i].last_unique_rx_ms = now;
        return isSlow ? 2 : 1;
      }
      if (history[i].last_seen_ms < history[oldestSlot].last_seen_ms) {
        oldestSlot = i;
      }
    } else if (emptySlot == -1) {
      emptySlot = i;
    }
  }
  int slot = (emptySlot != -1) ? emptySlot : oldestSlot;
  history[slot].active = true;
  strncpy(history[slot].callsign, pkt.callsign, 9);
  history[slot].last_sec_of_day = pkt.sec_of_day;
  history[slot].last_latitude = pkt.latitude;
  history[slot].last_longitude = pkt.longitude;
  history[slot].last_alt_ft = altFt;
  history[slot].last_rssi = rssi;
  history[slot].packet_count = 1;
  history[slot].last_seen_ms = now;
  history[slot].last_unique_rx_ms = now;
  return (now >= SLOW_MODE_THRESHOLD_MS) ? 2 : 1;
}
struct ProfilePoint {
  float altFt;
  float velV;
  unsigned long rxMillis;
};
const size_t PROFILE_BUF_SIZE = 120;
ProfilePoint profileBuf[PROFILE_BUF_SIZE];
size_t profileHead = 0;
size_t profileCount = 0;
unsigned int profileStride = 1;
unsigned int profileSkipCounter = 0;
void recordProfileSample(float altFt, float velV, unsigned long rxMillis, bool isNewCallsign) {
  if (isNewCallsign) {
    profileHead = 0;
    profileCount = 0;
    profileStride = 1;
    profileSkipCounter = 0;
  }
  if (profileFullFlight == 1) {
    // Decimate by stride so full flight fits inside 120 samples
    profileSkipCounter++;
    if (profileCount > 0 && profileSkipCounter < profileStride) {
      return;
    }
    profileSkipCounter = 0;
    // When buffer reaches 120 samples, keep every 2nd point (60 points) and double stride
    if (profileCount == PROFILE_BUF_SIZE) {
      for (size_t i = 0; i < PROFILE_BUF_SIZE / 2; i++) {
        profileBuf[i] = profileBuf[i * 2];
      }
      profileCount = PROFILE_BUF_SIZE / 2;
      profileHead = profileCount;
      profileStride *= 2;
    }
    profileBuf[profileHead] = { altFt, velV, rxMillis };
    profileHead++;
    profileCount++;
  } else {
    // Rolling 120-sample FIFO ring buffer
    profileBuf[profileHead] = { altFt, velV, rxMillis };
    profileHead = (profileHead + 1) % PROFILE_BUF_SIZE;
    if (profileCount < PROFILE_BUF_SIZE) {
      profileCount++;
    }
  }
}
// ==========================================
// 7b. BLE RTC Sync Movement Verification
// ==========================================
const unsigned long BLE_RTC_MOVE_WINDOW_MS = 60000UL;  // 1-minute observation window
char rtcRefCallsign[9] = { 0 };
double rtcRefLat = 0.0;
double rtcRefLon = 0.0;
unsigned long rtcRefStartMs = 0;
double calculateCoordMoveMeters(double lat1, double lon1, double lat2, double lon2) {
  const double DEG2RAD = PI / 180.0;
  const double EARTH_RADIUS_M = 6371000.0;
  double dLat = (lat2 - lat1) * DEG2RAD;
  double dLon = (lon2 - lon1) * DEG2RAD;
  double avgLat = ((lat1 + lat2) * 0.5) * DEG2RAD;
  double x = dLon * cos(avgLat);
  double y = dLat;
  return sqrt(x * x + y * y) * EARTH_RADIUS_M;
}
// ==========================================
// 8. Scan Callback
// ==========================================
class TelemetryScanCallbacks : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice advertisedDevice) override {
    if (!advertisedDevice.haveManufacturerData()) {
      return;
    }
    String mfgData = advertisedDevice.getManufacturerData();
    if (mfgData.length() != (2 + sizeof(TelemetryPacket))) {
      return;
    }
    const uint8_t* raw = (const uint8_t*)mfgData.c_str();
    uint16_t companyId = (uint16_t)raw[0] | ((uint16_t)raw[1] << 8);
    if (companyId != TARGET_COMPANY_ID) {
      return;
    }
    unsigned long now = millis();
    lastAnyPacketRxMs = now;
    hasReceivedPacketSinceBoot = true;
    TelemetryPacket pkt;
    memcpy(&pkt, &raw[2], sizeof(TelemetryPacket));
    pkt.callsign[8] = '\0';
    uint32_t alt = (uint32_t)(3.28084 * pkt.altitude);
    int rssi = advertisedDevice.getRSSI();
    unsigned long intervalMs = 0;
    bool isRepeatPayload = false;
    int status = evaluatePacket(pkt, alt, rssi, intervalMs, isRepeatPayload);
    if (status == 0) {
      return;
    }
    bool isSlowMode = (status == 2);
    double lat = pkt.latitude / 1000000.0;
    double lon = pkt.longitude / 1000000.0;
    double speedVal = pkt.speed / 100.0;
    double heading = (pkt.heading * 360.0) / 256.0;
    double velV = 196.85 * (pkt.vel_v / 100.0);
    double velH = 196.85 * (pkt.vel_h / 2.0);
    uint32_t totalSec = (uint32_t)pkt.sec_of_day * 2UL;
    uint8_t hh = (totalSec / 3600UL) % 24;
    uint8_t mm = (totalSec % 3600UL) / 60UL;
    uint8_t ss = totalSec % 60UL;
    bool isLockedOut = false;
    portENTER_CRITICAL(&dataMux);
    if (targetLocked && strncmp(lockedCallsign, pkt.callsign, 9) != 0) {
      isLockedOut = true;
    }
    portEXIT_CRITICAL(&dataMux);
    // If locked onto a different sonde, still update history[] (done above), then exit without stealing UI focus
    if (isLockedOut) {
      if (currentPage == PAGE_SONDE_LIST) {
        screenDirty = true;
      }
      return;
    }
    portENTER_CRITICAL(&dataMux);
    bool isNewCallsign = (!latestTelemetry.hasData || strncmp(latestTelemetry.callsign, pkt.callsign, 9) != 0);
    if (isNewCallsign) {
      minAltitude = (float)alt;
      maxAltitude = (float)alt;
      packetCount = 0;
    }
    packetCount++;
    if (!isRepeatPayload || isNewCallsign) {
      recordProfileSample((float)alt, (float)velV, now, isNewCallsign);
    }
    latestTelemetry.hasData = true;
    strncpy(latestTelemetry.callsign, pkt.callsign, 9);
    latestTelemetry.hh = hh;
    latestTelemetry.mm = mm;
    latestTelemetry.ss = ss;
    latestTelemetry.lat = lat;
    latestTelemetry.lon = lon;
    latestTelemetry.altFt = alt;
    latestTelemetry.speed = speedVal;
    latestTelemetry.heading = heading;
    latestTelemetry.velV = velV;
    latestTelemetry.velH = velH;
    latestTelemetry.rssi = rssi;
    latestTelemetry.intervalMs = intervalMs;
    latestTelemetry.isSlowMode = isSlowMode;
    latestTelemetry.isRepeatPayload = isRepeatPayload;
    latestTelemetry.rxMillis = now;
    portEXIT_CRITICAL(&dataMux);
    // Only sync time from BLE packet if an active GPS fix is NOT providing time
    // AND the sonde has moved >= bleRtcMinMoveMeters over at least a 1-minute window
    if (!GPSdataFlag) {
      bool allowBleRtcSync = false;
      if (strncmp(rtcRefCallsign, pkt.callsign, 9) != 0 || rtcRefStartMs == 0) {
        // First time seeing this callsign (or callsign changed): record baseline, do not sync RTC yet
        strncpy(rtcRefCallsign, pkt.callsign, 9);
        rtcRefLat = lat;
        rtcRefLon = lon;
        rtcRefStartMs = now;
      } else if ((now - rtcRefStartMs) >= BLE_RTC_MOVE_WINDOW_MS) {
        double movedMeters = calculateCoordMoveMeters(rtcRefLat, rtcRefLon, lat, lon);
        if (movedMeters >= (double)bleRtcMinMoveMeters) {
          allowBleRtcSync = true;
          // Roll baseline forward so movement continues to be verified each minute
          rtcRefLat = lat;
          rtcRefLon = lon;
          rtcRefStartMs = now;
        } else {
          // Sonde remained static over the 1-minute window; reset timer without syncing RTC
          rtcRefStartMs = now;
        }
      }
      if (allowBleRtcSync) {
        int localHour = ((int)hh + utcOffsetHours + 24) % 24;
        applyLocalTimeWithRollover(ss, mm, localHour, now);
        rtcSyncSource = RTC_SRC_BLE;
      }
    }
    screenDirty = true;
    sdSavePending = true;
    Serial.printf(
      "RX [%s @ %02u:%02u:%02u]%s%s (dt: %lu ms, RSSI: %d dBm) -> "
      "Lat: %.6f, Lon: %.6f, Alt: %lu ft, Spd: %.2f, Hdg: %.1f deg, VelV: %.2f ft/min, VelH: %.1f ft/min\n",
      pkt.callsign,
      hh, mm, ss,
      isSlowMode ? " [SLOW]" : "",
      isRepeatPayload ? " [CACHED]" : "",
      intervalMs,
      rssi,
      lat, lon, (unsigned long)alt, speedVal, heading, velV, velH);
  }
};
// ==========================================
// 9. Deep Sleep Helper
// ==========================================
void enterDeepSleep(bool renderSleepNotice = true) {
  if (deepSleepMode == 0) return;
  Serial.printf("Entering deep sleep for %lu minute(s)...\n", deepSleepMode);
  // Flush any pending sonde state to SD card before cutting power
  if (sdCardReady) {
    saveStateToSD();
  }
  // Stamp "SLEEPING" badge on the bottom-right corner while preserving the active screen
  if (renderSleepNotice) {
    renderDisplay();  // Ensure canvas holds the current page (important after timer wakeup!)
    canvas.fillRect(265, 274, 130, 22, 1);
    canvas.setTextColor(0);
    canvas.setFont(NULL);
    canvas.setTextSize(2);
    canvas.setCursor(273, 278);
    canvas.print("SLEEPING");
    pushCanvasToRLCD(false);
  }
  // Save active page so button wake restores the exact view
  rtcSavedPage = currentPage;
  rtcWasTimerSleep = true;
  // Cleanly shut down BLE & GPS UART + power off GPS MOSFET
  if (pBLEScan != nullptr) {
    pBLEScan->stop();
  }
  BLEDevice::deinit(false);
  if (gpsInstalled == 1) {
    gpsSerial.end();
    pinMode(gpsRxPin, INPUT);
    pinMode(gpsTxPin, INPUT);
    if (gpsPowerPin >= 0) {
      digitalWrite(gpsPowerPin, HIGH);  // HIGH turns P-Channel MOSFET OFF
      rtc_gpio_init((gpio_num_t)gpsPowerPin);
      rtc_gpio_set_direction((gpio_num_t)gpsPowerPin, RTC_GPIO_MODE_OUTPUT_ONLY);
      rtc_gpio_set_level((gpio_num_t)gpsPowerPin, 1);
      rtc_gpio_hold_en((gpio_num_t)gpsPowerPin);
    }
  }
  // Configure wakeup sources:
  // 1. Periodic RTC Timer
  uint64_t sleepUs = (uint64_t)deepSleepMode * 60ULL * 1000000ULL;
  esp_sleep_enable_timer_wakeup(sleepUs);
  // 2. GPIO 18 Button Press (active LOW) so user can wake the unit anytime
  rtc_gpio_pullup_en((gpio_num_t)buttonPin);
  rtc_gpio_pulldown_dis((gpio_num_t)buttonPin);
  esp_sleep_enable_ext0_wakeup((gpio_num_t)buttonPin, 0);
  Serial.flush();
  esp_deep_sleep_start();
}
// ==========================================
// 10. Main Setup & Loop
// ==========================================
void setup() {
  Serial.begin(115200);
  delay(200);
  // Release RTC holds from previous deep sleep cycle
  rtc_gpio_deinit((gpio_num_t)buttonPin);
  if (gpsPowerPin >= 0) {
    rtc_gpio_hold_dis((gpio_num_t)gpsPowerPin);
    rtc_gpio_deinit((gpio_num_t)gpsPowerPin);
  }
  // 1. Load compiled defaults, start hardware RTC (needed by loadStateFromSD), then mount SD & load /settings.txt
  loadSettings();
  initHardwareRTC();
  initSDCard();
  sdMaxHours = retainCallsign * 60000UL;
  esp_sleep_wakeup_cause_t wakeupReason = esp_sleep_get_wakeup_cause();
  bool isTimerWake = (wakeupReason == ESP_SLEEP_WAKEUP_TIMER) && rtcWasTimerSleep && (deepSleepMode > 0);
  bool isButtonWake = (wakeupReason == ESP_SLEEP_WAKEUP_EXT0) && rtcWasTimerSleep;
  // Restore saved page on deep-sleep wake, or use defaultPage on cold boot / reset
  if (isTimerWake || isButtonWake) {
    currentPage = isPageEnabled(rtcSavedPage) ? rtcSavedPage : getFirstEnabledPage();
  } else {
    currentPage = isPageEnabled(defaultPage) ? defaultPage : getFirstEnabledPage();
  }
  if (isTimerWake) {
    rtcWakeCount++;
    Serial.printf("Timer wakeup #%u: performing quick BLE scan for 0x3027 beacons...\n", rtcWakeCount);
    // Initialize RLCD and stamp "SCAN #X" in the bottom-right corner
    RlcdPort.RLCD_Init();
    renderDisplay();  // Keep the scanning/expired layout visible behind the badge
    canvas.fillRect(255, 274, 140, 22, 1);
    canvas.setTextColor(0);
    canvas.setFont(NULL);
    canvas.setTextSize(2);
    canvas.setCursor(262, 278);
    canvas.printf("SCAN #%u", rtcWakeCount);
    pushCanvasToRLCD(false);
    BLEDevice::init("");
    pBLEScan = BLEDevice::getScan();
    pBLEScan->setAdvertisedDeviceCallbacks(new TelemetryScanCallbacks(), true);
    pBLEScan->setActiveScan(false);
    pBLEScan->setInterval(100);
    pBLEScan->setWindow(99);
    lastAnyPacketRxMs = 0;
    unsigned long scanStart = millis();
    while ((millis() - scanStart) < (WAKE_BLE_SCAN_SEC * 1000UL)) {
      pBLEScan->start(1, false);
      pBLEScan->clearResults();
      if (lastAnyPacketRxMs > 0) {
        // Valid 0x3027 packet received! Break out and finish normal hardware init
        Serial.println("Valid 0x3027 beacon detected! Waking full system...");
        break;
      }
    }
    if (lastAnyPacketRxMs == 0) {
      // Nothing heard -> replace "SCAN #X" with "SLEEPING" and go back to sleep
      Serial.println("No 0x3027 beacons heard during wakeup window. Returning to sleep.");
      enterDeepSleep(true);
    }
  }
  // --- FULL SYSTEM INITIALIZATION (Cold boot, button wake, or beacon detected) ---
  rtcWasTimerSleep = false;
  rtcWakeCount = 0;  // Reset wakeup counter once awake or woken by user button
  initGPS();
  pinMode(buttonPin, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(buttonPin), onButtonPressISR, FALLING);
  if (!isTimerWake) {
    Serial.println("Initializing Waveshare RLCD 4.2...");
    RlcdPort.RLCD_Init();
  }
  analogReadResolution(12);
  analogSetPinAttenuation(BAT_ADC_PIN, ADC_11db);
  updateBatteryVoltage(true);
  if (pBLEScan == nullptr) {
    Serial.println("Initializing ESP32-S3 BLE Telemetry Receiver...");
    BLEDevice::init("");
    pBLEScan = BLEDevice::getScan();
    pBLEScan->setAdvertisedDeviceCallbacks(new TelemetryScanCallbacks(), true);
    pBLEScan->setActiveScan(false);
    pBLEScan->setInterval(100);
    pBLEScan->setWindow(99);
  }
  // Start initial boot timeout clock if no live packet arrived during wakeup scan
  if (lastAnyPacketRxMs == 0) {
    lastAnyPacketRxMs = millis();
  }
  renderDisplay();
  // Briefly display "SD CFG" badge on cold boot if /settings.txt overrides were applied
  if (!isTimerWake && sdSettingsLoaded) {
    canvas.fillRect(285, 274, 110, 22, 1);
    canvas.setTextColor(0);
    canvas.setFont(NULL);
    canvas.setTextSize(2);
    canvas.setCursor(296, 278);
    canvas.print("SD CFG");
    pushCanvasToRLCD(false);
    delay(1200);
    renderDisplay();
  }
  Serial.println("Scanning continuously for 0x3027 telemetry frames...");
}
void loop() {
  processSerialCommands();
  updateGPS();
  updateBatteryVoltage();
  pBLEScan->start(1, false);
  processSerialCommands();
  updateGPS();
  unsigned long now = millis();
  unsigned long activeTimeoutMs = getActiveTimeoutMs();
  bool isLost = (now - lastAnyPacketRxMs) >= activeTimeoutMs;
  if (isLost && !packetLossActive) {
    packetLossActive = true;
    screenDirty = true;
    Serial.printf("WARNING: No 0x3027 BLE packets received for %lu min.\n",
                  hasReceivedPacketSinceBoot ? retainCallsign : initialBootTimeout);
  } else if (!isLost && packetLossActive) {
    packetLossActive = false;
    screenDirty = true;
    Serial.println("INFO: 0x3027 BLE packet stream resumed.");
  }
  // Enter deep sleep once active timeout has expired (if deepSleepMode > 0)
  if (isLost && deepSleepMode > 0) {
    renderDisplay();       // Render final scanning / EXPIRED screen before sleeping
    enterDeepSleep(true);  // Save SD state and sleep until next check or button press
  }
  // Context-aware 3-second hold on GPIO 18:
  // - On Sonde List page: cycle target lock across active sondes
  // - On any other page: clear sonde history & /sonde_state.bin
  if (digitalRead(buttonPin) == LOW) {
    if (buttonHoldStartMs == 0) {
      buttonHoldStartMs = now;
      buttonHoldHandled = false;
    } else if (!buttonHoldHandled && (now - buttonHoldStartMs) >= 3000UL) {
      buttonHoldHandled = true;
      canvas.fillRect(45, 125, 310, 50, 1);
      canvas.setTextColor(0);
      canvas.setFont(NULL);
      canvas.setTextSize(2);
      if (currentPage == PAGE_SONDE_LIST) {
        cycleLockedSondeTarget();
        canvas.setCursor(65, 142);
        if (targetLocked) {
          canvas.printf("LOCKED: %s", lockedCallsign);
        } else {
          canvas.print("TARGET: AUTO (LATEST)");
        }
      } else {
        clearSondeHistory();
        canvas.setCursor(82, 142);
        canvas.print("HISTORY CLEARED");
      }
      pushCanvasToRLCD(false);
      delay(800);
      screenDirty = true;
    }
  } else {
    buttonHoldStartMs = 0;
    buttonHoldHandled = false;
  }
  if (screenDirty || (now - lastUiRefreshMs >= UI_REFRESH_INTERVAL_MS)) {
    screenDirty = false;
    lastUiRefreshMs = now;
    renderDisplay();
    if (sdSavePending) {
      sdSavePending = false;
      DisplayTelemetry snap;
      portENTER_CRITICAL(&dataMux);
      snap = latestTelemetry;
      portEXIT_CRITICAL(&dataMux);
      appendFlightLogCSV(snap);
      if (lastSdStateSaveMs == 0 || (now - lastSdStateSaveMs) >= 15000UL) {
        lastSdStateSaveMs = now;
        saveStateToSD();
      }
    }
  }
  pBLEScan->clearResults();
}