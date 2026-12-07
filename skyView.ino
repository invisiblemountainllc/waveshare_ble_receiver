void skyView()
{
  bool isMetric = (userUnits == 1);

  int16_t compassX2 = compassX + 110;
  int16_t compassY2 = compassY + 40;
  uint16_t radius2 = radius + 50;
  float myHeading;

  // True only when GPS is enabled in Settings, has an active fix, and speed exceeds movingSpeedThreshold
  bool isMovingMode = (gpsInstalled == 1) && GPSdataFlag && (mySpeed > movingSpeedThreshold);

  if (resetSerial == 1) {
    saveDistance = 0;  // set the distance to zero if no sonde is currently active
    vel_v = 0;         // set the vertical velocity to zero if no sonde is currently active
    speed = 0;         // set the horizontal to zero if no sonde is currently active
    altitude = 0;      // set the altitude to zero if no sonde is currently active
  }

  canvas.fillScreen(0);
  // frame
  canvas.fillRect(5, 5, 3, 290, 1);
  canvas.fillRect(395, 5, 3, 295, 1);
  canvas.fillRect(5, 5, 390, 3, 1);
  canvas.fillRect(5, 295, 390, 3, 1);

  // driving rose
  canvas.fillCircle(compassX2, compassY2, radius2 + 2, 1);
  canvas.fillCircle(compassX2, compassY2, radius2, 0);  // to make circle darker

  const char* labels[]  = {"Ahead", "", "Right", "", "Behind", "", "Left", ""};
  const char* labelsB[] = {" North", "", "East", "", "  South", "", "West", ""};
  const char* labelsC[] = {"M.North", "", "East", "", "  South", "", "West", ""};
  canvas.setFont(&FreeSerifBoldItalic9pt7b); // font for labels

  // draw compass tick marks
  for (int i = 0; i < 8; i++) {
    float angle = (i * 45 - 90) * (PI / 180.0);
    int16_t x1 = compassX2 + (radius2 - 7) * cos(angle);
    int16_t y1 = compassY2 + (radius2 - 7) * sin(angle);
    int16_t x2 = compassX2 + radius2 * cos(angle);
    int16_t y2 = compassY2 + radius2 * sin(angle);
    int16_t labelX = compassX2 + (radius2 + 5) * cos(angle);
    int16_t labelY = compassY2 + (radius2 + 5) * sin(angle);
    canvas.drawLine(x1, y1, x2, y2, 1);
    if (i == 0) {   // Ahead
      labelX = labelX - 25;
      labelY = labelY - 5;
    }
    if (i == 2) {   // Right
      labelX = labelX + 2;
      labelY = labelY + 4;
    }
    if (i == 4) {   // Behind
      labelX = labelX - 28;
      labelY = labelY + 15;
    }
    if (i == 6) {   // Left
      labelX = labelX - 35;
      labelY = labelY + 4;
    }
    canvas.setCursor(labelX, labelY); // draw labels
    if (isMovingMode) {
      canvas.print(labels[i]);
    } else {
      if (magDev != 0.0) canvas.print(labelsC[i]); // labels if you are using Magnetic Declination
      else canvas.print(labelsB[i]);               // labels for true north
    }
  }

  // draw secondary compass tick marks on compass
  for (int i = 1; i < 16; i += 2) {
    float angle = (i * 22.5 - 90) * (PI / 180.0);
    int16_t x1 = compassX2 + (radius2 - 3) * cos(angle);
    int16_t y1 = compassY2 + (radius2 - 3) * sin(angle);
    int16_t x2 = compassX2 + radius2 * cos(angle);
    int16_t y2 = compassY2 + radius2 * sin(angle);
    canvas.drawLine(x1, y1, x2, y2, 1);
  }

  float needleRad  = (bearing - 90) * (PI / 180);
  float sondeDrift = ((windDirection - 180) - 90) * (PI / 180);

  // elevation reference rings
  if (!isMovingMode) {
    canvas.drawCircle(compassX2, compassY2, radius2 / 3, 1);     // 30 degree reference
    canvas.drawCircle(compassX2, compassY2, radius2 * 2 / 3, 1); // 60 degree reference
  }

  // plot sonde skyview position ONLY when active BLE packets are present
  if (!resetSerial) {
    int16_t nx8 = compassX2 + ((90.0 - elevAngle) * radius2 / 90.0) * cos(((bearing - 90) + magDev) * PI / 180);
    int16_t ny8 = compassY2 + ((90.0 - elevAngle) * radius2 / 90.0) * sin(((bearing - 90) + magDev) * PI / 180);

    int16_t nx9  = nx8 + 8 * cos(sondeDrift - PI / 2);  // corner of wind triangle
    int16_t ny9  = ny8 + 8 * sin(sondeDrift - PI / 2);
    int16_t nx10 = nx8 + 8 * cos(sondeDrift + PI / 2);  // corner of wind triangle
    int16_t ny10 = ny8 + 8 * sin(sondeDrift + PI / 2);
    int16_t nx11 = nx8 + 20 * cos(sondeDrift);          // point of wind triangle
    int16_t ny11 = ny8 + 20 * sin(sondeDrift);
    canvas.fillTriangle(nx9, ny9, nx10, ny10, nx11, ny11, 1); // draw current wind direction

    if (!isMovingMode) {
      canvas.fillCircle(nx8, ny8, 8, 1);              // draw balloon position
      canvas.drawLine(nx8 - 4, ny8, nx8 + 4, ny8, 0); // horizontal cross
      canvas.drawLine(nx8, ny8 - 4, nx8, ny8 + 4, 0); // vertical cross
    }
  }

  // calculation of relative speed (negative means sonde is getting closer)
  float relativeSpeed = (hSpeed * cos((windDirection - courseToBalloon) * PI / 180.0)) -
                        (mySpeed * cos((myBearing - courseToBalloon) * PI / 180.0));

  if (isMovingMode) {
    myHeading = ((bearing - myBearing) - 90);
    needleRad = myHeading * PI / 180;
  } else {
    myHeading = bearing + magDev; // if not moving, use Magnetic North
  }
  if (myHeading < 0) myHeading = myHeading + 450;  // avoid negative headings (90 + 360 = 450)
  if (myHeading > 360) myHeading = myHeading - 360;

  int16_t nx  = compassX2 + (radius2) * cos(needleRad);
  int16_t ny  = compassY2 + (radius2) * sin(needleRad);
  int16_t nx6 = compassX2 + 8 * cos(needleRad - PI / 2);
  int16_t ny6 = compassY2 + 8 * sin(needleRad - PI / 2);
  int16_t nx7 = compassX2 + 8 * cos(needleRad + PI / 2);
  int16_t ny7 = compassY2 + 8 * sin(needleRad + PI / 2);

  canvas.fillCircle(compassX2, compassY2, 8, 1);
  canvas.fillCircle(compassX2, compassY2, 5, 0);

  if (isMovingMode) {
    canvas.fillCircle(compassX2, compassY2, 8, 1);
    canvas.fillTriangle(nx6, ny6, nx7, ny7, nx, ny, 1);
    canvas.fillCircle(compassX2, compassY2, 5, 0);
    canvas.drawCircle(compassX2, compassY2, 5, 1);
  }

  canvas.setFont(&DSEG7_Classic_Bold_36);
  canvas.setCursor(300, 50);
  canvas.print(String((myHeading), 0));
  canvas.setFont(&FreeSerif9pt7b);

  if (isMovingMode) {
    canvas.setCursor(305, 70);
    canvas.print(String("Heading"));
  } else {
    canvas.setCursor(305, 70);
    canvas.print(String("Bearing"));
  }

  canvas.setFont(&FreeSerif9pt7b);
  canvas.setCursor(13, 43);
  canvas.print(String(freq, 2) + " MHz");
  canvas.setCursor(13, 23);
  canvas.print(mySerial);
  canvas.setCursor(13, 63);

  int elapsedTime = (millis() - lastHeard) / 1000;
  if (!resetSerial) {
    float resetTime;
    String resetUnits;
    resetTime = ((sdMaxHours / 1000) - elapsedTime) / 60.0;
    resetUnits = " min";
    if (((sdMaxHours / 1000) - elapsedTime) > ((sdMaxHours / 1000) - 600))  // if received data < 10 minutes old
      canvas.print("Active: " + String(packetCount));
    else
      canvas.print("Reset: " + String(resetTime, 1) + resetUnits);
  }

  float dispRelSpeed = isMetric ? (relativeSpeed * 1.60934f) : relativeSpeed;
  float dispDist     = isMetric ? (distanceToSonde * 1.60934f) : distanceToSonde;

  canvas.setFont(&DSEG7_Classic_Bold_36);
  if (dispRelSpeed < 0)
    canvas.setCursor(270, 280);
  else
    canvas.setCursor(300, 280);
  canvas.print(String(dispRelSpeed, 0));
  canvas.setFont(&FreeSerif9pt7b);
  canvas.setCursor(280, 235);
  canvas.print(isMetric ? "Rel. Spd (km/h)" : "Rel. Speed");

  canvas.setFont(&DSEG7_Classic_Bold_36);
  canvas.setCursor(15, 280);
  canvas.print(String(dispDist, 1));
  canvas.setFont(&FreeSerif9pt7b);
  canvas.setCursor(20, 235);
  canvas.print(isMetric ? "Distance (km)" : "Distance");

  float dispAltitude = saveAltitude / 1000; // so display is in x1000 feet
  vel_v = vel_v * 196.9;                    // change meters per second to feet per minute
  speed = speed / 1.609;                    // change meters per second to mph

  pushCanvasToRLCD(false);
}
