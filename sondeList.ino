void computeSondeDistBearing(double rxLat, double rxLon, double rxAltFt,
                             double txLat, double txLon, double txAltFt,
                             float& outDistMi, float& outBearingDeg) {
  const double DEG2RAD = PI / 180.0;
  const double RAD2DEG = 180.0 / PI;
  const double EARTH_RADIUS_M = 6371000.0;

  double lat1 = rxLat * DEG2RAD;
  double lat2 = txLat * DEG2RAD;
  double dLat = (txLat - rxLat) * DEG2RAD;
  double dLon = (txLon - rxLon) * DEG2RAD;

  double a = sin(dLat / 2.0) * sin(dLat / 2.0) +
             cos(lat1) * cos(lat2) * sin(dLon / 2.0) * sin(dLon / 2.0);
  double c = 2.0 * atan2(sqrt(a), sqrt(1.0 - a));
  double groundDistFeet = (EARTH_RADIUS_M * c) * 3.28084;
  double dAltFeet = txAltFt - rxAltFt;

  double effectiveDistFeet = groundDistFeet;
  if (txAltFt > 10000.0) {
    effectiveDistFeet = sqrt((groundDistFeet * groundDistFeet) + (dAltFeet * dAltFeet));
  }
  outDistMi = (float)(effectiveDistFeet / 5280.0);

  double y = sin(dLon) * cos(lat2);
  double x = cos(lat1) * sin(lat2) - sin(lat1) * cos(lat2) * cos(dLon);
  double brng = atan2(y, x) * RAD2DEG;
  if (brng < 0.0) brng += 360.0;
  outBearingDeg = (float)brng;
}

void sondeList()
{
  bool isMetric = (userUnits == 1);

  canvas.fillScreen(0);
  canvas.setFont(NULL);
  canvas.setTextColor(1);
  canvas.setTextWrap(false);

  unsigned long now = millis();
  unsigned long retainTimeoutMs = retainCallsign * 60000UL;

  // Snapshot active sondes within retention window
  SondeHistory entries[MAX_TRACKED_SONDES];
  size_t count = 0;

  portENTER_CRITICAL(&dataMux);
  for (size_t i = 0; i < MAX_TRACKED_SONDES; i++) {
    if (history[i].active && (now - history[i].last_seen_ms) < retainTimeoutMs) {
      entries[count++] = history[i];
    }
  }
  portEXIT_CRITICAL(&dataMux);

  // Sort most recently seen sonde to the top
  for (size_t i = 0; i + 1 < count; i++) {
    for (size_t j = i + 1; j < count; j++) {
      if (entries[j].last_seen_ms > entries[i].last_seen_ms) {
        SondeHistory tmp = entries[i];
        entries[i] = entries[j];
        entries[j] = tmp;
      }
    }
  }

  // --- Header Bar ---
  canvas.setTextSize(2);
  canvas.setCursor(10, 10);
  if (targetLocked) {
    canvas.printf("LIST (%u/%u) [LOCK]", (unsigned int)count, (unsigned int)MAX_TRACKED_SONDES);
  } else {
    canvas.printf("LIST (%u/%u) [AUTO]", (unsigned int)count, (unsigned int)MAX_TRACKED_SONDES);
  }
  canvas.setCursor(330, 10);
  canvas.printf("[%u/%u]", getActivePageIndex(PAGE_SONDE_LIST), getActivePageCount());

  canvas.drawFastHLine(0, 34, RLCD_W, 1);
  canvas.drawFastHLine(0, 35, RLCD_W, 1);

  if (count == 0) {
    canvas.setTextSize(2);
    canvas.setCursor(20, 125);
    canvas.print("No sondes heard yet...");
    canvas.setCursor(20, 155);
    canvas.printf("Retention window: %lu min", retainCallsign);
    pushCanvasToRLCD(false);
    return;
  }

  // --- Column Headers ---
  canvas.setTextSize(1);
  canvas.setCursor(16, 44);
  canvas.print("CALLSIGN");
  canvas.setCursor(116, 44);
  canvas.print(isMetric ? "ALT (M)" : "ALT (FT)");
  canvas.setCursor(192, 44);
  canvas.print("DIST");
  canvas.setCursor(256, 44);
  canvas.print("BRG");
  canvas.setCursor(304, 44);
  canvas.print("RSSI");
  canvas.setCursor(354, 44);
  canvas.print("AGE");
  canvas.drawFastHLine(6, 56, RLCD_W - 12, 1);

  // --- Sonde Rows (Up to 8 rows, 24px spacing) ---
  for (size_t i = 0; i < count; i++) {
    int y = 63 + (int)(i * 24);
    bool isCurrentTarget = (mySerial == String(entries[i].callsign)) && !resetSerial;

    double txLat = entries[i].last_latitude / 1000000.0;
    double txLon = entries[i].last_longitude / 1000000.0;
    double txAlt = (double)entries[i].last_alt_ft;

    float distMi = 0.0f;
    float brgDeg = 0.0f;
    computeSondeDistBearing(userLatitude, userLongitude, userAlt, txLat, txLon, txAlt, distMi, brgDeg);

    unsigned long ageSec = (now - entries[i].last_seen_ms) / 1000UL;
    char ageStr[8];
    if (ageSec < 60) {
      snprintf(ageStr, sizeof(ageStr), "%lus", ageSec);
    } else {
      snprintf(ageStr, sizeof(ageStr), "%lum", ageSec / 60UL);
    }

    if (isCurrentTarget) {
      canvas.fillRect(6, y - 3, RLCD_W - 12, 20, 1);
      canvas.setTextColor(0);
    } else {
      canvas.setTextColor(1);
    }

    canvas.setTextSize(2);
    canvas.setCursor(10, y);
    canvas.printf("%c%-8s", isCurrentTarget ? '>' : ' ', entries[i].callsign);

    canvas.setTextSize(1);
    canvas.setCursor(116, y + 4);
    if (isMetric) {
      canvas.printf("%6lu", (unsigned long)roundf(entries[i].last_alt_ft * 0.3048f));
      canvas.setCursor(186, y + 4);
      canvas.printf("%5.1fkm", distMi * 1.60934f);
    } else {
      canvas.printf("%6lu", (unsigned long)entries[i].last_alt_ft);
      canvas.setCursor(186, y + 4);
      canvas.printf("%5.1fmi", distMi);
    }

    canvas.setCursor(254, y + 4);
    canvas.printf("%3.0f%c", brgDeg, (char)247);

    canvas.setCursor(302, y + 4);
    canvas.printf("%4ddB", entries[i].last_rssi);

    canvas.setCursor(354, y + 4);
    canvas.printf("%4s", ageStr);
  }

  canvas.setTextColor(1);

  // --- Footer Bar ---
  canvas.drawFastHLine(0, 266, RLCD_W, 1);
  canvas.setTextSize(1);

  canvas.setCursor(10, 276);
  canvas.printf("SD:%s | Hold 3s: %s | BAT:%.2fV",
                sdCardReady ? "OK" : "NO",
                targetLocked ? "Next/Auto" : "Lock Target",
                v_bat);

  pushCanvasToRLCD(false);
}
