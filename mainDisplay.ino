void mainDisplay()
{
  canvas.fillScreen(0);
  //frame
  canvas.fillRect(5, 5, 3, 290, 1);
  canvas.fillRect(395, 5, 3, 295, 1);
  canvas.fillRect(5, 5, 390, 3, 1);
  canvas.fillRect(5, 295, 390, 3, 1);

  //bat frame
  canvas.fillRect(318, 14, 60, 28, 1);
  canvas.fillRect(322, 18, 52, 20, 0);
  canvas.fillRect(378, 22, 5, 12, 1);

  //bet segments
  for(int i=0;i<batteryToSegments(v_bat);i++)
  canvas.fillRect(324+(i*10), 20, 7, 16, 1);

  // compass rose
  canvas.drawCircle(compassX,compassY,radius,1);
  canvas.drawCircle(compassX,compassY,radius+1,1);
//  if (GPSinstallFlag) canvas.drawCircle(compassX,compassY,8,1);
  const char* labels[]={"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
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
    canvas.drawLine(x1,y1,x2,y2,1);  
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
    canvas.setCursor(labelX,labelY); // draw labels
    canvas.print(labels[i]);
  }

  // draw secondary compass tick marks on compass
  for (int i = 1; i < 16; i += 2) {
    float angle = (i * 22.5 - 90) * (PI / 180.0);
    int16_t x1 = compassX + (radius - 3) * cos(angle);
    int16_t y1 = compassY + (radius - 3) * sin(angle);
    int16_t x2 = compassX + radius * cos(angle);
    int16_t y2 = compassY + radius * sin(angle);
    canvas.drawLine(x1,y1,x2,y2,1);  
  }

  float needleRad = (bearing - 90) * (PI / 180);
  int16_t nx = compassX + (radius - 10) * cos(needleRad);
  int16_t ny = compassY + (radius - 10) * sin(needleRad);
  int16_t nx2 = compassX + (radius) * cos(needleRad);
  int16_t ny2 = compassY + (radius) * sin(needleRad);
  int16_t nx3 = compassX + 8 * cos(needleRad); // so needle starts at a circle of radius 8
  int16_t ny3 = compassY + 8 * sin(needleRad);
  //canvas.drawLine(compassX, compassY, nx, ny, 1);
  canvas.drawCircle(compassX,compassY,8,1); // draw a small circle at the center
  canvas.drawLine(nx3, ny3, nx, ny, 1); // draw needle
  canvas.fillCircle(nx,ny,3,1); // draw a circle at end of the needle
  // draw second needle if using GPS and moving fast enough
  char timeStr[6];   // HH:MM\0
  sprintf(timeStr, "%02d:%02d", hr, minn);

  char secStr[4];   // HH:MM\0
  sprintf(secStr, "%02d",sec);

  int elapsedTime = (millis() - lastHeard) / 1000;
  canvas.setCursor(45,30);
  canvas.setFont(&FreeSerif9pt7b);
//  canvas.print("Age: " + String(elapsedTime));
if (!resetSerial) {
    float resetTime;
    String resetUnits;
      resetTime = ((sdMaxHours / 1000) - elapsedTime) / 60.0;
      resetUnits = " min";
    if (((sdMaxHours / 1000) - elapsedTime) > ((sdMaxHours / 1000) - 600))  // if received data < 10 minutes old
      canvas.print("Active: " + String(packetCount));    
    else {
      canvas.setCursor(40,30);
      canvas.print("Reset: " + String(resetTime, 1) + resetUnits);
    }
}

//  canvas.print("Bearing = " + String(bearing,0));

  float dispAltitude = saveAltitude / 1000; // so display is in x1000 feet
  vel_v = vel_v * 196.9; // change meters per second to feet per minute
  speed = speed / 1.609; // change meters per second to mph
  if (resetSerial == 1) {
    saveDistance = 0;  // set the distance to zero if no sonde is currently active
    vel_v = 0;  // set the vertical velocity to zero if no sonde is currently active
    speed = 0;  // set the horizontal to zero if no sonde is currently active
    altitude = 0;  // set the altitude to zero if no sonde is currently active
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
    canvas.print("V: " + String(vSpeed, 0));
    canvas.setCursor(180, 100);
    canvas.print("Altitude: " + String(dispAltitude * 1000, 1) + " feet");
    canvas.setCursor(265, 80);
    canvas.print("H: " + String(hSpeed, 1) + " mph");
    canvas.setCursor(180, 120);
    canvas.print("Elev Angle: " + String(elevAngle, 1) + " deg");
        canvas.setFont(&DSEG7_Classic_Bold_84);
    canvas.setCursor(20, 280);
    canvas.print(String(distanceToSonde, 1));
  }

  else {
    canvas.setCursor(180, 80);
    canvas.print ("GPS mode is off"); //canvas.print (GPSmessage1);
    canvas.setCursor(180, 100);
    canvas.print ("WiFi is connected");
    //canvas.setCursor(180, 120);
    canvas.setCursor(180, 160);
    String strMyRtcHour, strMyRtcMinute, strMyRtcSecond;
    if (rtc.getHour() < 10) strMyRtcHour = "0"+ String(rtc.getHour());
    else strMyRtcHour = String(rtc.getHour());
        if (rtc.getMinute() < 10) strMyRtcMinute = "0"+ String(rtc.getMinute());
    else strMyRtcMinute = String(rtc.getMinute());
           if (rtc.getSecond() < 10) strMyRtcSecond = "0"+ String(rtc.getSecond());
    else strMyRtcSecond = String(rtc.getSecond());

        int clockHour = rtc.getHour();
    if (clockHour > 12) clockHour = clockHour - 12;
    if (clockHour < 10) {
        canvas.setFont(&DSEG7_Classic_Bold_36);
        canvas.setCursor(240, 280);
        canvas.print(strMyRtcSecond);
        }
        else {
        canvas.setFont(&DSEG7_Classic_Bold_36);
        canvas.setCursor(310, 280);
        canvas.print(strMyRtcSecond);
        }

          canvas.setFont(&DSEG7_Classic_Bold_84);
    canvas.setCursor(10, 280);
    canvas.print(String(clockHour) + ":" + strMyRtcMinute);

    canvas.setFont(&FreeSerif9pt7b);  
    
//    canvas.print("RTC: " + strMyRtcHour + ":" + strMyRtcMinute + ":" + strMyRtcSecond);
    if (resetSerial == 1) {
    canvas.setCursor(180, 140);
    canvas.print("Waiting on Sonde Packet");
    }
  }  

// altitude graphic
if (!resetSerial) {
  canvas.drawRoundRect(320, 170, 30, 120, 5, 1);
  canvas.fillRoundRect(320+5, 286-dispAltitude, 20, dispAltitude, 5, 1);
  canvas.setFont(&FreeSerif12pt7b);
  canvas.setCursor(305, 160); 
  if (vSpeed < sdBurst) {
    canvas.setCursor(225, 160);
    String strMinAlt = String(minAltitude,0);
    int strLength = strMinAlt.length();
    String pad = "";
    if (strLength < 5) { pad = " "; }
    if (strLength < 4) { pad = "  "; }
    canvas.print(pad + String(minAltitude, 0) + " - " + String(maxAltitude, 0));
  } 
  else {
    canvas.setCursor(305, 160);
    canvas.print(String(maxAltitude, 0));
  }
} 

 if (sdGpsInstalled) {
  canvas.setFont(&FreeSerif9pt7b);
  canvas.setCursor(355, 240);
  canvas.print("GPS");
 }

 if ((sdGpsInstalled) && (GPSdataFlag)) { 
   canvas.setFont(&FreeSerif9pt7b);
   canvas.setCursor(355,260);
   if (sdGpsInstalled) canvas.print("Yes");
 }

pushCanvasToRLCD(false);
}