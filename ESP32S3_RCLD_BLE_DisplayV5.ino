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
#include <ESP32Time.h> // by fbiego, 2.0.6 or later
#include "display_bsp.h"
#include <Wire.h>
#include "PCF85063A-SOLDERED.h"
#include <TinyGPS++.h> // Library TinyGPSPlus by Mikal Hart 13.0.0, or later (look for this author)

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

enum DisplayPage {
  PAGE_PRIMARY = 0,
  PAGE_MAIN_DISPLAY,
  PAGE_SKY_VIEW,
  PAGE_GPS_INFO,
  PAGE_COUNT
};

volatile uint8_t currentPage = PAGE_PRIMARY;
volatile unsigned long lastButtonIsrMs = 0;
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
unsigned long retainCallsign = 120; // Minutes to retain sonde data after last packet
float movingSpeedThreshold = 5.0; // mph threshold for dual-needle compass on mainDisplay



const int compassX = 95;
const int compassY = 120;
const int radius = 55;
float v_bat = 4.1;

int batteryToSegments(float v) {
  if (v >= 4.05) return 5;
  if (v >= 3.90) return 4;
  if (v >= 3.75) return 3;
  if (v >= 3.60) return 2;
  if (v >= 3.45) return 1;
  return 0;
}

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
    gpsSerial.begin(gpsBaud, SERIAL_8N1, gpsRxPin, gpsTxPin);
    Serial.printf("GPS initialized on Serial2 (RX:%d, TX:%d) @ %lu baud\n",
                  gpsRxPin, gpsTxPin, (unsigned long)gpsBaud);
  } else {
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
bool packetLossActive = false;
unsigned long lastUiRefreshMs = 0;

portMUX_TYPE dataMux = portMUX_INITIALIZER_UNLOCKED;
DisplayTelemetry latestTelemetry;

const uint16_t TARGET_COMPANY_ID = 0x3027;
BLEScan* pBLEScan = nullptr;

const size_t MAX_TRACKED_SONDES = 8;
SondeHistory history[MAX_TRACKED_SONDES];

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
    canvas.setCursor(20, 120);
    canvas.print("Scanning for 0x3027 beacons...");
    canvas.setCursor(20, 155);
    if (isLost) {
      canvas.print("Status: NO SIGNAL (>60s)");
    } else {
      canvas.printf("Uptime: %lu s", now / 1000);
    }
    if (gpsInstalled == 1) {
      canvas.setCursor(20, 190);
      canvas.print(GPSdataFlag ? "GPS: 3D FIX ACTIVE" : "GPS: SEARCHING...");
    }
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
  
  unsigned long retainTimeoutMs = retainCallsign * 60000UL;
  bool isLost = (now - lastAnyPacketRxMs) >= retainTimeoutMs;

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
    default:
      renderPrimaryPage(d, now, isLost, PAGE_PRIMARY);
      break;
  }
}
// ==========================================
// 7. Deduplication & Per-Sonde Interval Tracking
// ==========================================
int evaluatePacket(const TelemetryPacket& pkt, unsigned long& outIntervalMs, bool& outIsRepeatPayload) {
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
        outIntervalMs = now - history[i].last_unique_rx_ms;
        bool isSlow = (outIntervalMs >= SLOW_MODE_THRESHOLD_MS);
        if (sameData && !isSlow) {
          return 0;
        }
        outIsRepeatPayload = sameData;
        history[i].last_sec_of_day = pkt.sec_of_day;
        history[i].last_latitude = pkt.latitude;
        history[i].last_longitude = pkt.longitude;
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
  history[slot].last_seen_ms = now;
  history[slot].last_unique_rx_ms = now;
  return (now >= SLOW_MODE_THRESHOLD_MS) ? 2 : 1;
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
    TelemetryPacket pkt;
    memcpy(&pkt, &raw[2], sizeof(TelemetryPacket));
    pkt.callsign[8] = '\0';
    unsigned long intervalMs = 0;
    bool isRepeatPayload = false;
    int status = evaluatePacket(pkt, intervalMs, isRepeatPayload);
    if (status == 0) {
      return;
    }
    bool isSlowMode = (status == 2);
    double lat = pkt.latitude / 1000000.0;
    double lon = pkt.longitude / 1000000.0;
    uint32_t alt = (uint32_t)(3.28084 * pkt.altitude);
    double speedVal = pkt.speed / 100.0;
    double heading = (pkt.heading * 360.0) / 256.0;
    double velV = 196.85 * (pkt.vel_v / 100.0);
    double velH = 196.85 * (pkt.vel_h / 2.0);
    int rssi = advertisedDevice.getRSSI();
    uint32_t totalSec = (uint32_t)pkt.sec_of_day * 2UL;
    uint8_t hh = (totalSec / 3600UL) % 24;
    uint8_t mm = (totalSec % 3600UL) / 60UL;
    uint8_t ss = totalSec % 60UL;
    portENTER_CRITICAL(&dataMux);
    if (!latestTelemetry.hasData || strncmp(latestTelemetry.callsign, pkt.callsign, 9) != 0) {
      minAltitude = (float)alt;
      maxAltitude = (float)alt;
      packetCount = 0;
    }
    packetCount++;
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
// 9. Main Setup & Loop
// ==========================================
void setup() {
  Serial.begin(115200);
  delay(1000);
  loadSettings();
  sdMaxHours = retainCallsign * 60000UL;
  initGPS();
  initHardwareRTC();
  pinMode(buttonPin, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(buttonPin), onButtonPressISR, FALLING);
  Serial.println("Initializing Waveshare RLCD 4.2...");
  RlcdPort.RLCD_Init();
  renderDisplay();
  Serial.println("Initializing ESP32-S3 BLE Telemetry Receiver...");
  BLEDevice::init("");
  pBLEScan = BLEDevice::getScan();
  pBLEScan->setAdvertisedDeviceCallbacks(new TelemetryScanCallbacks(), true);
  pBLEScan->setActiveScan(false);
  pBLEScan->setInterval(100);
  pBLEScan->setWindow(99);
  lastAnyPacketRxMs = millis();
  Serial.println("Scanning continuously for 0x3027 telemetry frames...");
}

void loop() {
  updateGPS();
  pBLEScan->start(1, false);
  updateGPS();

  unsigned long now = millis();
  unsigned long retainTimeoutMs = retainCallsign * 60000UL;
  bool isLost = (now - lastAnyPacketRxMs) >= retainTimeoutMs;

  if (isLost && !packetLossActive) {
    packetLossActive = true;
    screenDirty = true;
    Serial.println("WARNING: No 0x3027 BLE packets received for 60s (Signal Lost).");
  } else if (!isLost && packetLossActive) {
    packetLossActive = false;
    screenDirty = true;
    Serial.println("INFO: 0x3027 BLE packet stream resumed.");
  }
  if (screenDirty || (now - lastUiRefreshMs >= UI_REFRESH_INTERVAL_MS)) {
    screenDirty = false;
    lastUiRefreshMs = now;
    renderDisplay();
  }
  pBLEScan->clearResults();
}
