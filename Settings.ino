void loadSettings() {
  userUnits      = 0; // 0 = Imperial (ft, mi, mph, ft/m), 1 = Metric (m, km, km/h, m/s)
  userLatitude   = 43.543902;
  userLongitude  = -116.113621;
  userAlt        = 3017.0;
  utcOffsetHours = -7; // -7 for MST (Boise), -6 for MDT
  magDev = -12.57; // set this to 0.0 if you want to use true North instead of Magnetic North
  retainCallsign     = 60;  // Minutes to retain last BLE packet data after a packet is heard (and go to deep sleep, if enabled below)
  initialBootTimeout = 5;    // Minutes to stay awake on boot/button wake if NO packet is heard yet (First boot). Recommend minimum of 5 minutes!
  deepSleepMode      = 10;   // Minutes between wakeups in deep sleep (0 = disabled)
  movingSpeedThreshold = 5.0;    // Speed in mph to switch to dual-needle compass in mainDisplay.ino
  profileFullFlight    = 1;      // 1 = full-flight auto-compress, 0 = 120-sample rolling window
  bleRtcMinMoveMeters  = 15.0;   // Minimum sonde movement in meters over 1 minute required before BLE can sync RTC

  // Display Page Toggles (true = included in button rotation, false = hidden)
  enablePagePrimary       = true;
  enablePageMainDisplay   = true;
  enablePageSkyView       = true;
  enablePageGpsInfo       = true;
  enablePageFlightProfile = true;
  enablePageSondeList     = true;
  enablePageRtcClock      = true;

  // Startup Default Page (PAGE_PRIMARY, PAGE_MAIN_DISPLAY, PAGE_SKY_VIEW,
  // PAGE_GPS_INFO, PAGE_FLIGHT_PROFILE, PAGE_SONDE_LIST, or PAGE_RTC_CLOCK)
  defaultPage = PAGE_PRIMARY;

  // GPS settings
  gpsInstalled = 0;  // if you have a hardware GPS module connected, then gpsInstalled = 1
  gpsBaud = 38400;   // this is the speed of your GPS module. Typically, this is 9600 but the new RS41 module is 38400
  gpsRxPin = 3;      // these are the GPIO pins where your GPS module is connected
  gpsTxPin = 2;
  gpsPowerPin = 1;  // P-Channel MOSFET gate pin (-1 if not used, LOW = ON, HIGH = OFF)

}
