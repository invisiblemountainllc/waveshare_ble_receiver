void loadSettings() {
  userLatitude   = 44.713902;
  userLongitude  = -115.183621;
  userAlt        = 3017.0;
  utcOffsetHours = -7; // -7 for MST (Boise), -6 for MDT
  magDev = -12.57; // set this to 0.0 if you want to use true North instead of Magnetic North
  retainCallsign     = 120;  // Minutes to retain last BLE packet data after a packet is heard (120 = 2 hours)
  initialBootTimeout = 5;    // Minutes to stay awake on boot/button wake if NO packet is heard yet
  deepSleepMode      = 10;   // Minutes between wakeups in deep sleep (0 = disabled)
  movingSpeedThreshold = 5.0;    // Speed in mph to switch to dual-needle compass in mainDisplay.ino
  profileFullFlight    = 1;      // 1 = full-flight auto-compress, 0 = 120-sample rolling window

  // GPS settings
  gpsInstalled = 0;  // if you have a hardware GPS module connected, then gpsInstalled = 1
  gpsBaud = 38400;   // this is the speed of your GPS module. Typically, this is 9600 but the new RS41 module is 38400
  gpsRxPin = 3;      // these are the GPIO pins where your GPS module is connected
  gpsTxPin = 2;
  gpsPowerPin = 1;  // P-Channel MOSFET gate pin (-1 if not used, LOW = ON, HIGH = OFF)

}
