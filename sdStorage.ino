#include "FS.h"
#include "SD_MMC.h"
#include <time.h>

#define SD_MMC_CLK 38
#define SD_MMC_CMD 21
#define SD_MMC_D0  39

const char* STATE_FILE_PATH = "/sonde_state.bin";
const char* CSV_LOG_PATH    = "/flight_log.csv";
const uint32_t STATE_MAGIC  = 0x534F4E44; // "SOND"

bool sdCardReady = false;
volatile bool sdSavePending = false;
unsigned long lastSdStateSaveMs = 0;

struct PersistedState {
  uint32_t magic;
  time_t savedEpoch;
  DisplayTelemetry latest;
  SondeHistory history[MAX_TRACKED_SONDES];
  float minAlt;
  float maxAlt;
  unsigned long packetCnt;
};

time_t getCurrentRtcEpoch() {
  struct tm t = {0};
  t.tm_year = rtc.getYear() - 1900;
  t.tm_mon  = rtc.getMonth(); // ESP32Time getMonth() is 0-11
  t.tm_mday = rtc.getDay();
  t.tm_hour = rtc.getHour();
  t.tm_min  = rtc.getMinute();
  t.tm_sec  = rtc.getSecond();
  return mktime(&t);
}

void loadStateFromSD() {
  if (!sdCardReady || !SD_MMC.exists(STATE_FILE_PATH)) {
    return;
  }

  File f = SD_MMC.open(STATE_FILE_PATH, FILE_READ);
  if (!f || f.size() != sizeof(PersistedState)) {
    if (f) f.close();
    Serial.println("SD state file missing or size mismatch; starting fresh.");
    return;
  }

  PersistedState st;
  f.read((uint8_t*)&st, sizeof(PersistedState));
  f.close();

  if (st.magic != STATE_MAGIC) {
    Serial.println("SD state magic invalid; ignoring.");
    return;
  }

  time_t nowEpoch = getCurrentRtcEpoch();
  long elapsedSec = (long)(nowEpoch - st.savedEpoch);
  unsigned long retainSec = retainCallsign * 60UL;

  // Only restore if RTC time is valid and saved data is still inside retainCallsign window
  if (elapsedSec < 0 || (unsigned long)elapsedSec >= retainSec) {
    Serial.printf("SD saved state expired (%ld s old, limit %lu s).\n", elapsedSec, retainSec);
    return;
  }

  unsigned long nowMs = millis();
  unsigned long ageMs = (unsigned long)elapsedSec * 1000UL;
  // Anchor restored timestamps safely relative to current millis()
  unsigned long syntheticRxMs = (nowMs > ageMs) ? (nowMs - ageMs) : 1UL;

  portENTER_CRITICAL(&dataMux);
  latestTelemetry = st.latest;
  latestTelemetry.rxMillis = syntheticRxMs;
  minAltitude = st.minAlt;
  maxAltitude = st.maxAlt;
  packetCount = st.packetCnt;

  for (size_t i = 0; i < MAX_TRACKED_SONDES; i++) {
    history[i] = st.history[i];
    if (history[i].active) {
      history[i].last_seen_ms = syntheticRxMs;
      history[i].last_unique_rx_ms = syntheticRxMs;
    }
  }
  portEXIT_CRITICAL(&dataMux);

  if (latestTelemetry.hasData) {
    lastAnyPacketRxMs = syntheticRxMs;
    screenDirty = true;
    Serial.printf("Restored sonde %s from SD (%ld s old).\n", latestTelemetry.callsign, elapsedSec);
  }
}

void initSDCard() {
  // MUST call setPins before begin() on ESP32-S3-RLCD-4.2 to avoid Octal PSRAM pin conflict
  SD_MMC.setPins(SD_MMC_CLK, SD_MMC_CMD, SD_MMC_D0);

  if (!SD_MMC.begin("/sdcard", true)) {
    sdCardReady = false;
    Serial.println("SD_MMC mount failed (no card inserted or not FAT32).");
    return;
  }

  sdCardReady = true;
  Serial.printf("SD_MMC mounted (1-bit). Card size: %llu MB\n", SD_MMC.cardSize() / (1024ULL * 1024ULL));

  // Create CSV header if flight_log.csv does not exist yet
  if (!SD_MMC.exists(CSV_LOG_PATH)) {
    File csv = SD_MMC.open(CSV_LOG_PATH, FILE_WRITE);
    if (csv) {
      csv.println("LocalDate,LocalTime,UTC,Callsign,Lat,Lon,Alt_ft,Speed,Heading_deg,VelV_fpm,VelH_fpm,RSSI_dBm,Dist_mi,Bearing_deg");
      csv.close();
    }
  }

  loadStateFromSD();
}

void saveStateToSD() {
  if (!sdCardReady) return;

  PersistedState st;
  st.magic      = STATE_MAGIC;
  st.savedEpoch = getCurrentRtcEpoch();

  portENTER_CRITICAL(&dataMux);
  st.latest    = latestTelemetry;
  st.minAlt    = minAltitude;
  st.maxAlt    = maxAltitude;
  st.packetCnt = packetCount;
  for (size_t i = 0; i < MAX_TRACKED_SONDES; i++) {
    st.history[i] = history[i];
  }
  portEXIT_CRITICAL(&dataMux);

  File f = SD_MMC.open(STATE_FILE_PATH, FILE_WRITE);
  if (f) {
    f.write((const uint8_t*)&st, sizeof(PersistedState));
    f.close();
  }
}

void appendFlightLogCSV(const DisplayTelemetry& d) {
  if (!sdCardReady || !d.hasData) return;

  File csv = SD_MMC.open(CSV_LOG_PATH, FILE_APPEND);
  if (!csv) return;

  csv.printf("%04d-%02d-%02d,%02d:%02d:%02d,%02u:%02u:%02u,%s,%.6f,%.6f,%lu,%.2f,%.1f,%.1f,%.1f,%d,%.2f,%.1f\n",
             rtc.getYear(), rtc.getMonth() + 1, rtc.getDay(),
             rtc.getHour(), rtc.getMinute(), rtc.getSecond(),
             d.hh, d.mm, d.ss,
             d.callsign, d.lat, d.lon, (unsigned long)d.altFt,
             d.speed, d.heading, d.velV, d.velH, d.rssi,
             distanceToSonde, bearing);
  csv.close();
}

void clearSondeHistory() {
  portENTER_CRITICAL(&dataMux);
  for (size_t i = 0; i < MAX_TRACKED_SONDES; i++) {
    history[i] = SondeHistory();
  }
  latestTelemetry = DisplayTelemetry();
  minAltitude = 999999.0f;
  maxAltitude = 0.0f;
  packetCount = 0;
  profileHead  = 0;
  profileCount = 0;
  profileStride      = 1;
  profileSkipCounter = 0;


  portEXIT_CRITICAL(&dataMux);

  resetSerial       = 1;
  mySerial          = "NONE";

  targetLocked      = false;
  lockedCallsign[0] = '\0';

  saveDistance      = 0.0f;
  distanceToSonde   = 0.0f;
  lastAnyPacketRxMs = 0;
  sdSavePending     = false;

  if (sdCardReady && SD_MMC.exists(STATE_FILE_PATH)) {
    SD_MMC.remove(STATE_FILE_PATH);
    Serial.println("Deleted /sonde_state.bin from SD card.");
  }

  Serial.println("Sonde history cleared.");
  screenDirty = true;
}

void cycleLockedSondeTarget() {
  unsigned long now = millis();
  unsigned long retainTimeoutMs = retainCallsign * 60000UL;

  SondeHistory entries[MAX_TRACKED_SONDES];
  size_t count = 0;

  portENTER_CRITICAL(&dataMux);
  for (size_t i = 0; i < MAX_TRACKED_SONDES; i++) {
    if (history[i].active && (now - history[i].last_seen_ms) < retainTimeoutMs) {
      entries[count++] = history[i];
    }
  }
  portEXIT_CRITICAL(&dataMux);

  if (count == 0) {
    targetLocked = false;
    lockedCallsign[0] = '\0';
    return;
  }

  // Sort most recently seen first (matches the table order on screen)
  for (size_t i = 0; i + 1 < count; i++) {
    for (size_t j = i + 1; j < count; j++) {
      if (entries[j].last_seen_ms > entries[i].last_seen_ms) {
        SondeHistory tmp = entries[i];
        entries[i] = entries[j];
        entries[j] = tmp;
      }
    }
  }

  // Find current locked index; advance to next sonde, or wrap back to AUTO mode
  int nextIdx = 0;
  if (targetLocked) {
    int curIdx = -1;
    for (size_t i = 0; i < count; i++) {
      if (strncmp(entries[i].callsign, lockedCallsign, 9) == 0) {
        curIdx = (int)i;
        break;
      }
    }
    if (curIdx >= 0 && (size_t)(curIdx + 1) < count) {
      nextIdx = curIdx + 1;
    } else {
      // Wrapped past end of list -> return to AUTO (most recent) mode
      targetLocked = false;
      lockedCallsign[0] = '\0';
      nextIdx = 0;
    }
  } else {
    targetLocked = true;
    // If multiple sondes exist and index 0 is already active, jump straight to index 1
    if (count > 1 && mySerial == String(entries[0].callsign)) {
      nextIdx = 1;
    } else {
      nextIdx = 0;
    }
  }

  if (targetLocked) {
    strncpy(lockedCallsign, entries[nextIdx].callsign, 9);
    lockedCallsign[8] = '\0';
  }

  // Immediately populate latestTelemetry from the selected history slot
  const SondeHistory& sel = entries[nextIdx];
  uint32_t totalSec = (uint32_t)sel.last_sec_of_day * 2UL;

  portENTER_CRITICAL(&dataMux);
  latestTelemetry.hasData = true;
  strncpy(latestTelemetry.callsign, sel.callsign, 9);
  latestTelemetry.hh = (totalSec / 3600UL) % 24;
  latestTelemetry.mm = (totalSec % 3600UL) / 60UL;
  latestTelemetry.ss = totalSec % 60UL;
  latestTelemetry.lat = sel.last_latitude / 1000000.0;
  latestTelemetry.lon = sel.last_longitude / 1000000.0;
  latestTelemetry.altFt = sel.last_alt_ft;
  latestTelemetry.rssi = sel.last_rssi;
  latestTelemetry.rxMillis = sel.last_seen_ms;
  minAltitude = (float)sel.last_alt_ft;
  maxAltitude = (float)sel.last_alt_ft;
  packetCount = sel.packet_count;
  profileHead = 0;
  profileCount = 0;
  portEXIT_CRITICAL(&dataMux);

  lastAnyPacketRxMs = sel.last_seen_ms;
  screenDirty = true;
}

