void flightProfile()
{
  canvas.fillScreen(0);
  canvas.setFont(NULL);
  canvas.setTextColor(1);
  canvas.setTextWrap(false);

  // --- Header Bar ---
  canvas.setTextSize(2);
  canvas.setCursor(10, 10);
  if (mySerial != "NONE" && !resetSerial) {
    canvas.printf("PROFILE: %s", mySerial.c_str());
  } else {
    canvas.print("FLIGHT PROFILE");
  }
  canvas.setCursor(330, 10);
  canvas.printf("[%u/%u]", PAGE_FLIGHT_PROFILE + 1, PAGE_COUNT);
  canvas.drawFastHLine(0, 34, RLCD_W, 1);
  canvas.drawFastHLine(0, 35, RLCD_W, 1);

  if (profileCount < 2 || resetSerial == 1) {
    canvas.setTextSize(2);
    canvas.setCursor(20, 125);
    canvas.print("Collecting flight samples...");
    canvas.setCursor(20, 155);
    canvas.printf("Samples buffered: %u / 2 min", (unsigned int)profileCount);
    pushCanvasToRLCD(false);
    return;
  }

  // --- Compute Min/Max Bounds Across Ring Buffer ---
  float altMin = 999999.0f;
  float altMax = -999999.0f;
  float vvAbsMax = 500.0f; // Minimum +/-500 ft/min scale so small noise doesn't look huge

  for (size_t i = 0; i < profileCount; i++) {
    size_t idx = (profileHead + PROFILE_BUF_SIZE - profileCount + i) % PROFILE_BUF_SIZE;
    float a = profileBuf[idx].altFt;
    float v = fabsf(profileBuf[idx].velV);
    if (a < altMin) altMin = a;
    if (a > altMax) altMax = a;
    if (v > vvAbsMax) vvAbsMax = v;
  }

  // Pad altitude range slightly so flat traces don't divide by zero
  if ((altMax - altMin) < 200.0f) {
    float mid = (altMax + altMin) * 0.5f;
    altMin = max(0.0f, mid - 100.0f);
    altMax = mid + 100.0f;
  }
  // Round vertical speed scale up to next 500 ft/min step
  vvAbsMax = ceilf(vvAbsMax / 500.0f) * 500.0f;

  // --- Plot Area Geometry ---
  const int plotX = 58;
  const int plotY = 58;
  const int plotW = 284;
  const int plotH = 176;
  const int zeroY = plotY + (plotH / 2);

  // Frame & Left/Right Axis Labels
  canvas.drawRect(plotX, plotY, plotW, plotH, 1);

  canvas.setTextSize(1);
  // Left Y-axis: Altitude (solid)
  canvas.setCursor(4, plotY - 12);
  canvas.print("ALT(ft)");
  canvas.setCursor(4, plotY);
  canvas.printf("%.0fk", altMax / 1000.0f);
  canvas.setCursor(4, plotY + plotH - 8);
  canvas.printf("%.0fk", altMin / 1000.0f);

  // Right Y-axis: Vertical Velocity (dashed)
  canvas.setCursor(plotX + plotW + 4, plotY - 12);
  canvas.print("Vv(fpm)");
  canvas.setCursor(plotX + plotW + 4, plotY);
  canvas.printf("+%.0f", vvAbsMax);
  canvas.setCursor(plotX + plotW + 4, zeroY - 4);
  canvas.print("0");
  canvas.setCursor(plotX + plotW + 4, plotY + plotH - 8);
  canvas.printf("-%.0f", vvAbsMax);

  // Legend at top of plot
  canvas.drawFastHLine(plotX + 6, 45, 18, 1);
  canvas.drawFastHLine(plotX + 6, 46, 18, 1);
  canvas.setCursor(plotX + 28, 42);
  canvas.print("Altitude");

  for (int dx = 0; dx < 18; dx += 4) {
    canvas.drawFastHLine(plotX + 115 + dx, 45, 2, 1);
  }
  canvas.setCursor(plotX + 137, 42);
  canvas.print("Vert Spd");

//  canvas.setCursor(plotX + 205, 42);
//  canvas.printf("Peak:%.0fk", maxAltitude / 1000.0f);

  canvas.setCursor(plotX + 195, 42);
  canvas.printf("%s Pk:%.0fk", (profileFullFlight == 1) ? "[FULL]" : "[ROLL]", maxAltitude / 1000.0f);


  // Dotted zero-line for Vertical Velocity
  for (int x = plotX + 2; x < plotX + plotW - 2; x += 4) {
    canvas.drawPixel(x, zeroY, 1);
  }

  // --- Plot Altitude (Thick Solid) & Vertical Speed (Dashed) ---
  int prevX = 0, prevAltY = 0, prevVvY = 0;

  for (size_t i = 0; i < profileCount; i++) {
    size_t idx = (profileHead + PROFILE_BUF_SIZE - profileCount + i) % PROFILE_BUF_SIZE;
    float a = profileBuf[idx].altFt;
    float v = profileBuf[idx].velV;

    int x = plotX + 2 + (int)((i * (plotW - 4)) / (profileCount - 1));

    float altNorm = (a - altMin) / (altMax - altMin);
    int altY = plotY + plotH - 2 - (int)(altNorm * (plotH - 4));
    altY = constrain(altY, plotY + 2, plotY + plotH - 2);

    float vvNorm = constrain(v / vvAbsMax, -1.0f, 1.0f);
    int vvY = zeroY - (int)(vvNorm * ((plotH / 2) - 3));
    vvY = constrain(vvY, plotY + 2, plotY + plotH - 2);

    if (i > 0) {
      // Thick solid line for Altitude
      canvas.drawLine(prevX, prevAltY, x, altY, 1);
      canvas.drawLine(prevX, prevAltY + 1, x, altY + 1, 1);

      // Dashed / dotted trace for Vertical Velocity
      if (i % 2 == 1) {
        canvas.drawLine(prevX, prevVvY, x, vvY, 1);
      }
    }

    prevX = x;
    prevAltY = altY;
    prevVvY = vvY;
  }

  // --- Footer Bar: Live Alt, Vv, TTG & Span ---
  canvas.drawFastHLine(0, 246, RLCD_W, 1);
  canvas.setTextSize(2);
  canvas.setCursor(10, 254);
  canvas.printf("ALT:%luft  Vv:%+.0ffpm", (unsigned long)saveAltitude, vSpeed);

  canvas.setTextSize(1);
  canvas.setCursor(10, 278);

  size_t oldestIdx = (profileHead + PROFILE_BUF_SIZE - profileCount) % PROFILE_BUF_SIZE;
  size_t newestIdx = (profileHead + PROFILE_BUF_SIZE - 1) % PROFILE_BUF_SIZE;
  float spanMin = (profileBuf[newestIdx].rxMillis - profileBuf[oldestIdx].rxMillis) / 60000.0f;

  if (vSpeed < -100.0f && saveAltitude > userAlt) {
    float ttgMin = (saveAltitude - userAlt) / fabsf(vSpeed);
    canvas.printf("Samples:%u (%.1fm) | Est. Touchdown: %.1f min (at %.0fft)",
                  (unsigned int)profileCount, spanMin, ttgMin, userAlt);
  } else {
    canvas.printf("Samples:%u (%.1fm) | Status: %s",
                  (unsigned int)profileCount, spanMin,
                  (vSpeed > 100.0f) ? "ASCENDING" : "LEVEL / FLOATING");
  }

  pushCanvasToRLCD(false);
}
