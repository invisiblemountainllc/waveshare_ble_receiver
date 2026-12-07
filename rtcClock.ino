void rtcClock() {
  // Poll SHTC3 only while viewing this page, and at most once every 30 seconds
  updateSHTC3(false);

  canvas.fillScreen(0);
  canvas.setFont(NULL);
  canvas.setTextColor(1);
  canvas.setTextWrap(false);

  // --- Header Bar ---
  canvas.setTextSize(2);
  canvas.setCursor(10, 10);
  canvas.print("LOCAL CLOCK");

  canvas.setTextSize(1);
  canvas.setCursor(268, 14);
  canvas.print(getRtcSyncBadge());

  canvas.setTextSize(2);
  canvas.setCursor(330, 10);
  canvas.printf("[%u/%u]", getActivePageIndex(PAGE_RTC_CLOCK), getActivePageCount());

  canvas.drawFastHLine(0, 34, RLCD_W, 1);
  canvas.drawFastHLine(0, 35, RLCD_W, 1);

  // --- Read Current Local Time from ESP32Time RTC ---
  int hour24 = rtc.getHour(true);
  int minute = rtc.getMinute();
  int second = rtc.getSecond();
  int day    = rtc.getDay();
  int month  = rtc.getMonth() + 1;
  int year   = rtc.getYear();
  float tempCorrectC = -3.0;

  char hmStr[8];
  char secStr[6];
  snprintf(hmStr, sizeof(hmStr), "%02d:%02d", hour24, minute);
  snprintf(secStr, sizeof(secStr), ":%02d", second);

  // --- Large 7-Segment Hours & Minutes ---
  canvas.setFont(&DSEG7_Classic_Bold_84);
  canvas.setTextSize(1);
  canvas.setCursor(14, 165);
  canvas.print(hmStr);

  // --- Medium 7-Segment Seconds ---
  canvas.setFont(&DSEG7_Classic_Bold_36);
  canvas.setTextSize(1);
  canvas.setCursor(312, 165);
  canvas.print(secStr);

  // --- Date & UTC Offset Row ---
  canvas.setFont(NULL);
  canvas.setTextSize(2);
  canvas.setCursor(14, 195);
  canvas.printf("%04d-%02d-%02d", year, month, day);

  canvas.setCursor(285, 195);
  canvas.printf("UTC%+d", utcOffsetHours);

  // --- SHTC3 Temperature & Humidity Row ---
  canvas.drawFastHLine(0, 224, RLCD_W, 1);
  canvas.setCursor(14, 236);
  if (shtc3HasValidReading) {
    float tempF = ((shtc3TempC + tempCorrectC) * 1.8f) + 32.0f;
    canvas.printf("TEMP: %.1fF (%.1fC)  RH: %.0f%%", tempF, shtc3TempC + tempCorrectC, shtc3Humidity);
  } else {
    canvas.print("TEMP: --.-F   RH: --%");
  }

  // --- Footer Bar ---
  canvas.drawFastHLine(0, 266, RLCD_W, 1);
  canvas.setCursor(10, 276);
  canvas.printf("SYNC: %s", getRtcSyncBadge());

  canvas.setCursor(280, 276);
  canvas.printf("BAT:%.2fV", v_bat);

  pushCanvasToRLCD(false);
}
