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
#include "PCF85063A-SOLDERED.h"
#include <TinyGPS++.h>  // Library TinyGPSPlus by Mikal Hart 13.0.0, or later
#include "esp_sleep.h"
#include "driver/rtc_io.h"

#define RTC_SDA_PIN 13  // used for a realtime clock display. The time is updated and saved on receiving BLE packets
#define RTC_SCL_PIN 14

PCF85063A hwRtc;
unsigned long lastHwRtcSyncMs = 0;

// Forward declarations for sketch tabs & helpers
void loadSettings();
void initHardwareRTC();
void initGPS();
void updateGPS();
void mainDisplay();
void skyView();
void gpsInformation();
void flightProfile();
void sondeList();

// Forward declarations for sdStorage.ino
void initSDCard();
void saveStateToSD();
void appendFlightLogCSV(const DisplayTelemetry& d);
void clearSondeHistory();

extern bool sdCardReady;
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
const char* versionName = "0.97";

enum DisplayPage {
  PAGE_PRIMARY = 0,
  PAGE_MAIN_DISPLAY,
  PAGE_SKY_VIEW,
  PAGE_GPS_INFO,
  PAGE_FLIGHT_PROFILE,
  PAGE_SONDE_LIST,
  PAGE_COUNT
};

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

void initHardwareRTC() {
  Wire.begin(RTC_SDA_PIN, RTC_SCL_PIN);
  hwRtc.begin();

  uint8_t curSec = hwRtc.getSecond();
  uint8_t curMin = hwRtc.getMinute();
  uint8_t curHour = hwRtc.getHour();
  uint8_t curDay = hwRtc.getDay();
  uint8_t curMonth = hwRtc.getMonth();
  uint16_t curYear = hwRtc.getYear();

  if (curYear < 2025) {
    curYear = 2026;
    curMonth = 1;
    curDay = 1;
  }

  rtc.setTime(curSec, curMin, curHour, curDay, curMonth, curYear);
  Serial.printf("RTC loaded from PCF85063A: %02u:%02u:%02u\n", curHour, curMin, curSec);
}

// ==========================================
// 1. Settings & Bridge Variables
// ==========================================
// Populated by loadSettings() in Settings.ino
double userLatitude = 0.0;
double userLongitude = 0.0;
double userAlt = 0.0;
int utcOffsetHours = -7;
float magDev = -12.57;
unsigned long retainCallsign = 120;    // Minutes to retain sonde data after last packet
unsigned long initialBootTimeout = 5;  // Minutes to stay awake on boot/button wake if no packet heard yet
unsigned long deepSleepMode = 10;      // Minutes to sleep between BLE checks (0 = off)
const int WAKE_BLE_SCAN_SEC = 12;      // Seconds to listen for slow-mode (10s) beacons on wakeup
float movingSpeedThreshold = 5.0;      // mph threshold for dual-needle compass on mainDisplay
int profileFullFlight = 1;             // 1 = full-flight compression, 0 = rolling 120-sample window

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

    unsigned long now = millis();
    if (lastHwRtcSyncMs == 0 || (now - lastHwRtcSyncMs) >= 60000UL) {
      lastHwRtcSyncMs = now;
      hwRtc.setTime(localHour, mm, ss);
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
    currentPage = (currentPage + 1) % PAGE_COUNT;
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
void renderPrimaryPage(const DisplayTelemetry& d, unsigned long now, bool isLost, uint8_t pageNum) {
  canvas.fillScreen(0);
  canvas.setFont(NULL);
  canvas.setTextColor(1);
  canvas.setTextWrap(false);
  // --- Header Bar ---
  canvas.setTextSize(2);
  canvas.setCursor(10, 10);
  canvas.print("BLE TELEMETRY (0x3027)");
  canvas.setCursor(330, 10);
  canvas.printf("[%u/%u]", pageNum + 1, PAGE_COUNT);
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

    // Show sleep countdown while initialBootTimeout is active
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

    // --- Version & Battery Footer (X = 10..202, leaving X = 255..395 open for SCAN #X / SLEEPING) ---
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
  // --- Coordinates & Altitude ---
  canvas.setTextSize(2);
  canvas.setCursor(10, 114);
  canvas.printf("LAT: %10.6f", d.lat);
  canvas.setCursor(10, 142);
  canvas.printf("LON: %10.6f", d.lon);
  canvas.setCursor(10, 170);
  canvas.printf("ALT: %lu ft", (unsigned long)d.altFt);
  canvas.drawFastHLine(0, 196, RLCD_W, 1);
  // --- Speed, Heading & Vertical/Horizontal Velocities ---
  canvas.setCursor(10, 208);
  canvas.printf("SPD: %.2f", d.speed);
  canvas.setCursor(205, 208);
  canvas.printf("HDG: %.1f deg", d.heading);
  canvas.setCursor(10, 236);
  canvas.printf("Vv: %+.1f ft/m", d.velV);
  canvas.setCursor(205, 236);
  canvas.printf("Vh: %.1f ft/m", d.velH);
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
    if (!GPSdataFlag) {
      int localHour = ((int)hh + utcOffsetHours + 24) % 24;
      rtc.setTime(ss, mm, localHour, rtc.getDay(), rtc.getMonth() + 1, rtc.getYear());
      if (lastHwRtcSyncMs == 0 || (now - lastHwRtcSyncMs) >= 60000UL) {
        lastHwRtcSyncMs = now;
        hwRtc.setTime(localHour, mm, ss);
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
  loadSettings();
  sdMaxHours = retainCallsign * 60000UL;
  esp_sleep_wakeup_cause_t wakeupReason = esp_sleep_get_wakeup_cause();
  bool isTimerWake = (wakeupReason == ESP_SLEEP_WAKEUP_TIMER) && rtcWasTimerSleep && (deepSleepMode > 0);
  // Restore the page the user was viewing before sleep
  currentPage = rtcSavedPage;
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
  initHardwareRTC();
  initSDCard();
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
  Serial.println("Scanning continuously for 0x3027 telemetry frames...");
}
void loop() {
  updateGPS();
  updateBatteryVoltage();
  pBLEScan->start(1, false);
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