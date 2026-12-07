void mainDisplay()
{
  bool isMetric = (userUnits == 1);

  canvas.fillScreen(0);
  // frame
  canvas.fillRect(5, 5, 3, 290, 1);
  canvas.fillRect(395, 5, 3, 295, 1);
  canvas.fillRect(5, 5, 390, 3, 1);
  canvas.fillRect(5, 295, 390, 3, 1);

  // bat frame
  canvas.fillRect(318, 14, 60, 28, 1);
  canvas.fillRect(322, 18, 52, 20, 0);
  canvas.fillRect(378, 22, 5, 12, 1);

  // bat segments
  for (int i = 0; i < batteryToSegments(v_bat); i++)
    canvas.fillRect(324 + (i * 10), 20, 7, 16, 1);

  // compass rose
  canvas.drawCircle(compassX, compassY, radius, 1);
  canvas.drawCircle(compassX, compassY, radius + 1, 1);
  const char* labels[] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
  canvas.setFont(&FreeSerifBoldItalic9pt7b); // font for labels

  // draw compass tick marks
  for (int i = 0; i < 8; i++) {
    float angle = (i * 45 - 90) * (PI / 180.0);
    int16_t x1 = compassX + (radius - 7) * cos(angle);
    int16_t y1 = compassY + (radius - 7) * sin(angle);
    int16_t x2 = compassX + radius * cos(angle);
    int16_t y2 = compassY + radius * sin(angle);
    int16_t labelX = compassX + (radius + 5) * cos(angle);
    int16_t labelY = compassY + (radius + 5) * sin(angle);
    canvas.drawLine(x1, y1, x2, y2, 1);
    if (i == 0) labelX = labelX - 5;
    if (i == 2) labelY = labelY + 5;
    if (i == 3) {
      labelX = labelX + 4;
      labelY = labelY + 7;
    }
    if (i == 4) {
      labelX = labelX - 5;
      labelY = labelY + 10;
    }
    if (i == 5) {
      labelX = labelX - 28;
      labelY = labelY + 10;
    }
    if (i == 6) {
      labelX = labelX - 16;
      labelY = labelY + 5;
    }
    if (i == 7) {
      labelX = labelX - 23;
      labelY = labelY + 0;
    }
    canvas.setCursor(labelX, labelY); // draw labels
    canvas.print(labels[i]);
  }

  // draw secondary compass tick marks on compass
  for (int i = 1; i < 16; i += 2) {
    float angle = (i * 22.5 - 90) * (PI / 180.0);
    int16_t x1 = compassX + (radius - 3) * cos(angle);
    int16_t y1 = compassY + (radius - 3) * sin(angle);
    int16_t x2 = compassX + radius * cos(angle);
    int16_t y2 = compassY + radius * sin(angle);
    canvas.drawLine(x1, y1, x2, y2, 1);
  }

  // draw center hub & compass needle(s)
  canvas.drawCircle(compassX, compassY, 8, 1); // draw a small circle at the center

  bool showDualNeedles = (gpsInstalled == 1) && GPSdataFlag && (mySpeed >= movingSpeedThreshold);

  if (showDualNeedles) {
    // 1. Shorter needle: Sonde bearing (with small circle tip)
    float sondeRad = (bearing - 90.0) * (PI / 180.0);
    int16_t sxStart = compassX + 8 * cos(sondeRad);
    int16_t syStart = compassY + 8 * sin(sondeRad);
    int16_t sxEnd   = compassX + (radius - 18) * cos(sondeRad);
    int16_t syEnd   = compassY + (radius - 18) * sin(sondeRad);
    canvas.drawLine(sxStart, syStart, sxEnd, syEnd, 1);
    canvas.fillCircle(sxEnd, syEnd, 3, 1);

    // 2. Longer needle: User driving heading (pointed triangle tip)
    float driveRad = (myBearing - 90.0) * (PI / 180.0);
    int16_t dxTip   = compassX + (radius - 4) * cos(driveRad);
    int16_t dyTip   = compassY + (radius - 4) * sin(driveRad);
    int16_t dxLeft  = compassX + 8 * cos(driveRad - PI / 2.0);
    int16_t dyLeft  = compassY + 8 * sin(driveRad - PI / 2.0);
    int16_t dxRight = compassX + 8 * cos(driveRad + PI / 2.0);
    int16_t dyRight = compassY + 8 * sin(driveRad + PI / 2.0);
    canvas.fillTriangle(dxLeft, dyLeft, dxRight, dyRight, dxTip, dyTip, 1);
  } else {
    // Single needle: Sonde bearing
    float needleRad = (bearing - 90.0) * (PI / 180.0);
    int16_t nx3 = compassX + 8 * cos(needleRad);
    int16_t ny3 = compassY + 8 * sin(needleRad);
    int16_t nx  = compassX + (radius - 10) * cos(needleRad);
    int16_t ny  = compassY + (radius - 10) * sin(needleRad);
    canvas.drawLine(nx3, ny3, nx, ny, 1);
    canvas.fillCircle(nx, ny, 3, 1);
  }

  char timeStr[6]; // HH:MM\0
  sprintf(timeStr, "%02d:%02d", hr, minn);

  char secStr[4]; // SS\0
  sprintf(secStr, "%02d", sec);

  int elapsedTime = (millis() - lastHeard) / 1000;
  canvas.setCursor(45, 30);
  canvas.setFont(&FreeSerif9pt7b);
  if (!resetSerial) {
    float resetTime;
    String resetUnits;
    resetTime = ((sdMaxHours / 1000) - elapsedTime) / 60.0;
    resetUnits = " min";
    if (((sdMaxHours / 1000) - elapsedTime) > ((sdMaxHours / 1000) - 600)) // if received data < 10 minutes old
      canvas.print("Active: " + String(packetCount));
    else {
      canvas.setCursor(40, 30);
      canvas.print("Reset: " + String(resetTime, 1) + resetUnits);
    }
  }

  float dispAltitude = saveAltitude / 1000; // so display is in x1000 feet (bar height scaling)
  vel_v = vel_v * 196.9;                    // change meters per second to feet per minute
  speed = speed / 1.609;                    // change meters per second to mph
  if (resetSerial == 1) {
    saveDistance = 0; // set the distance to zero if no sonde is currently active
    vel_v = 0;        // set the vertical velocity to zero if no sonde is currently active
    speed = 0;        // set the horizontal to zero if no sonde is currently active
    altitude = 0;     // set the altitude to zero if no sonde is currently active
  }

  // sonde serial number
  canvas.fillRect(170, 15, 130, 3, 1);
  canvas.setTextColor(1);
  canvas.setFont(&FreeSerif9pt7b);
  canvas.setCursor(170, 38);
  canvas.print(mySerial);

  canvas.setFont(&FreeSerif9pt7b);
  if (!resetSerial) {
    canvas.drawRoundRect(170, 59, 200, 75, 5, 1);
    canvas.setCursor(180, 80);
    if (isMetric) {
      canvas.print("V: " + String(vSpeed / 196.8504f, 1) + " m/s");
      canvas.setCursor(180, 100);
      canvas.print("Altitude: " + String(saveAltitude * 0.3048f, 0) + " m");
      canvas.setCursor(270, 80);
      canvas.print("H: " + String(hSpeed * 1.60934f, 0) + " km/h");
    } else {
      canvas.print("V: " + String(vSpeed, 0));
      canvas.setCursor(180, 100);
      canvas.print("Altitude: " + String(dispAltitude * 1000, 1) + " feet");
      canvas.setCursor(265, 80);
      canvas.print("H: " + String(hSpeed, 1) + " mph");
    }
    canvas.setCursor(180, 120);
    canvas.print("Elev Angle: " + String(elevAngle, 1) + " deg");
    canvas.setFont(&DSEG7_Classic_Bold_84);
    canvas.setCursor(20, 280);
    float dispDist = isMetric ? (distanceToSonde * 1.60934f) : distanceToSonde;
    canvas.print(String(dispDist, 1));
  } else {
    canvas.setCursor(180, 80);
    if (gpsInstalled != 1) {
      canvas.print("GPS mode is off");
    } else {
      canvas.print("GPS mode is on");
      canvas.setCursor(180, 100);
      if (!GPSdataFlag) {
        canvas.print("Waiting on GPS fix");
      } else {
        canvas.print("GPS locked");
      }
    }
    canvas.setCursor(180, 160);

    String strMyRtcHour, strMyRtcMinute, strMyRtcSecond;
    if (rtc.getHour() < 10) strMyRtcHour = "0" + String(rtc.getHour());
    else strMyRtcHour = String(rtc.getHour());
    if (rtc.getMinute() < 10) strMyRtcMinute = "0" + String(rtc.getMinute());
    else strMyRtcMinute = String(rtc.getMinute());
    if (rtc.getSecond() < 10) strMyRtcSecond = "0" + String(rtc.getSecond());
    else strMyRtcSecond = String(rtc.getSecond());

    int clockHour = rtc.getHour();
    if (clockHour > 12) clockHour = clockHour - 12;
    if (clockHour < 10) {
      canvas.setFont(&DSEG7_Classic_Bold_36);
      canvas.setCursor(240, 280);
      canvas.print(strMyRtcSecond);
    } else {
      canvas.setFont(&DSEG7_Classic_Bold_36);
      canvas.setCursor(310, 280);
      canvas.print(strMyRtcSecond);
    }

    canvas.setFont(&DSEG7_Classic_Bold_84);
    canvas.setCursor(10, 280);
    canvas.print(String(clockHour) + ":" + strMyRtcMinute);

    canvas.setFont(&FreeSerif9pt7b);

    if (resetSerial == 1) {
      canvas.setCursor(180, 140);
      canvas.print("Waiting on Sonde Packet");
    }
  }

  // altitude graphic
  if (!resetSerial) {
    float dispMinAlt = isMetric ? (minAltitude * 0.3048f) : minAltitude;
    float dispMaxAlt = isMetric ? (maxAltitude * 0.3048f) : maxAltitude;

    canvas.drawRoundRect(320, 170, 30, 120, 5, 1);
    canvas.fillRoundRect(320 + 5, 286 - dispAltitude, 20, dispAltitude, 5, 1);
    canvas.setFont(&FreeSerif12pt7b);
    canvas.setCursor(305, 160);
    if (vSpeed < sdBurst) {
      canvas.setCursor(225, 160);
      String strMinAlt = String(dispMinAlt, 0);
      int strLength = strMinAlt.length();
      String pad = "";
      if (strLength < 5) { pad = " "; }
      if (strLength < 4) { pad = "  "; }
      canvas.print(pad + String(dispMinAlt, 0) + " - " + String(dispMaxAlt, 0));
    } else {
      canvas.setCursor(305, 160);
      canvas.print(String(dispMaxAlt, 0));
    }
  }

  pushCanvasToRLCD(false);
}
