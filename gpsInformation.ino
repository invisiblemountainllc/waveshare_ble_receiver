void gpsInformation() {
  bool isMetric = (userUnits == 1);

  canvas.fillScreen(0);
  canvas.setFont(NULL);
  canvas.setTextColor(1);
  canvas.setTextWrap(false);

  // --- Header Bar ---
  canvas.setTextSize(2);
  canvas.setCursor(10, 10);
  canvas.print("GPS DIAGNOSTICS");
  canvas.setCursor(330, 10);
  canvas.printf("[%u/%u]", getActivePageIndex(PAGE_GPS_INFO), getActivePageCount());
  canvas.drawFastHLine(0, 34, RLCD_W, 1);
  canvas.drawFastHLine(0, 35, RLCD_W, 1);

  // --- Status Badge & Hardware Info ---
  canvas.setTextSize(2);
  canvas.setCursor(10, 46);
  if (gpsInstalled != 1) {
    canvas.print("MODE: FIXED (Settings)");
    canvas.drawRect(275, 42, 115, 24, 1);
    canvas.setCursor(285, 46);
    canvas.print("GPS OFF");
  } else if (GPSdataFlag) {
    canvas.printf("UART2: %lu baud", (unsigned long)gpsBaud);
    canvas.fillRect(275, 42, 115, 24, 1);
    canvas.setTextColor(0);
    canvas.setCursor(285, 46);
    canvas.print("GPS FIX");
    canvas.setTextColor(1);
  } else {
    canvas.printf("UART2: %lu baud", (unsigned long)gpsBaud);
    canvas.drawRect(260, 42, 130, 24, 1);
    canvas.setCursor(268, 46);
    canvas.print("NO FIX...");
  }

  canvas.drawFastHLine(0, 72, RLCD_W, 1);

  // --- Coordinates & Altitude ---
  canvas.setTextSize(2);
  canvas.setCursor(10, 82);
  canvas.printf("LAT: %10.6f", userLatitude);

  canvas.setCursor(10, 108);
  canvas.printf("LON: %10.6f", userLongitude);

  canvas.setCursor(10, 134);
  if (isMetric) {
    canvas.printf("ALT: %.1f m", userAlt * 0.3048);
  } else {
    canvas.printf("ALT: %.1f ft", userAlt);
  }

  canvas.drawFastHLine(0, 158, RLCD_W, 1);

  // --- Speed & Heading ---
  canvas.setCursor(10, 168);
  if (isMetric) {
    canvas.printf("SPD: %.1f km/h", mySpeed * 1.60934f);
  } else {
    canvas.printf("SPD: %.1f mph", mySpeed);
  }
  canvas.setCursor(205, 168);

  bool hasValidHeading = (gpsInstalled == 1) && GPSdataFlag && (mySpeed >= movingSpeedThreshold);
  if (hasValidHeading) {
    float magHdg = myBearing + magDev;
    if (magHdg < 0.0f) magHdg += 360.0f;
    if (magHdg >= 360.0f) magHdg -= 360.0f;
    canvas.printf("HDG: %.0fT/%.0fM", myBearing, magHdg);
  } else {
    canvas.print("HDG: --- (STATIC)");
  }

  // --- Satellites, HDOP & Fix Age ---
  uint32_t sats = (gpsInstalled == 1 && gps.satellites.isValid()) ? gps.satellites.value() : 0;
  double hdop = (gpsInstalled == 1 && gps.hdop.isValid()) ? gps.hdop.hdop() : 99.9;
  uint32_t age = (gpsInstalled == 1 && gps.location.isValid()) ? gps.location.age() : 0;

  canvas.setCursor(10, 194);
  canvas.printf("SATS: %lu", (unsigned long)sats);
  canvas.setCursor(140, 194);
  if (gpsInstalled == 1 && gps.hdop.isValid()) {
    canvas.printf("HDOP: %.2f", hdop);
  } else {
    canvas.print("HDOP: --");
  }

  canvas.setCursor(10, 220);
  if (gpsInstalled == 1 && gps.location.isValid()) {
    canvas.printf("FIX AGE: %lu ms", (unsigned long)age);
  } else {
    canvas.printf("PINS: RX=%d  TX=%d", gpsRxPin, gpsTxPin);
  }

  canvas.drawFastHLine(0, 244, RLCD_W, 1);

  // --- GPS UTC Time & NMEA Parser Health ---
  canvas.setTextSize(1);
  canvas.setCursor(10, 254);
  if (gpsInstalled == 1 && gps.time.isValid() && gps.date.isValid()) {
    canvas.printf("GPS UTC: %04d-%02d-%02d %02d:%02d:%02d",
                  gps.date.year(), gps.date.month(), gps.date.day(),
                  gps.time.hour(), gps.time.minute(), gps.time.second());
  } else {
    canvas.printf("RTC LOCAL: %02d:%02d:%02d (UTC%+d)",
                  rtc.getHour(), rtc.getMinute(), rtc.getSecond(), utcOffsetHours);
  }

  canvas.setCursor(10, 274);
  if (gpsInstalled == 1) {
    canvas.printf("NMEA:%lu/%lu | SD:%s | BAT:%.2fV",
                  (unsigned long)gps.passedChecksum(),
                  (unsigned long)gps.failedChecksum(),
                  sdCardReady ? "OK" : "NO",
                  v_bat);
  } else {
    canvas.printf("GPS off | SD: %s | BAT: %.2fV",
                  sdCardReady ? "OK" : "NO SD",
                  v_bat);
  }

  pushCanvasToRLCD(false);
}
