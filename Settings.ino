void loadSettings() {
  userLatitude   = 43.543902;
  userLongitude  = -116.113621;
  userAlt        = 3017.0;
  utcOffsetHours = -7; // -7 for MST (Boise), -6 for MDT
  magDev = -12.57; // set this to 0.0 if you want to use true North instead of Magnetic North
  retainCallsign = 120;    // Minutes to retain last BLE packet data (120 = 2 hours)
  movingSpeedThreshold = 5.0;    // Speed in mph to switch to dual-needle compass in mainDisplay.ino

  // GPS settings
  gpsInstalled = 1;
  gpsBaud = 38400;
  gpsRxPin = 3;
  gpsTxPin = 2;
}
