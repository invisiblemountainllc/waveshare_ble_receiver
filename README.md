# ESP32-S3 RLCD Radiosonde BLE Telemetry Display

An Arduino firmware project for the **Waveshare ESP32-S3-RLCD-4.2** (400×300 reflective monochrome ST7305 display) that passively scans for custom `0x3027` BLE telemetry advertisements (27-byte radiosonde payloads), computes live 3D/2D navigation geometry, logs flight telemetry to an onboard microSD card, syncs the hardware RTC, and renders seven switchable views via a single hardware button. Questions or comments? [Email me](mailto:gregg@invisiblemountainllc.com)

---

## Features

* **Passive BLE `0x3027` Scanner:** Decodes 27-byte manufacturer-specific telemetry frames (`callsign`, `latitude`, `longitude`, `altitude`, `speed`, `heading`, `sec_of_day`, `vel_v`, and `vel_h`) with 8-slot per-callsign deduplication (`SondeHistory`) and slow-mode detection (`>= 7s`).
* **Six Switchable Display Views (GPIO 18 Short Press):** Debounced falling-edge hardware interrupt cycles through six screens:
  1. **Primary BLE Telemetry (`[1/6]`):** Live/cached/stale status badge, callsign, unpacked UTC timestamp, battery voltage (`BAT: X.XXV`), coordinates, altitude, speeds, heading, RSSI, packet interval (`dt`), and packet age.
  2. **Main Tracker (`mainDisplay.ino`):** Compass rose with automatic single-needle (sonde bearing) or dual-needle mode (shorter sonde bearing + longer vehicle heading when moving above `movingSpeedThreshold`), 7-segment distance readout, vertical/horizontal speeds, elevation angle, altitude bar graph, 5-segment battery gauge, and local RTC clock when waiting on packets.
  3. **SkyView Polar Plot (`skyView.ino`):** North-up (stationary) or Heading-up (moving above `movingSpeedThreshold`) polar elevation chart with 30°/60° reference rings, sonde sky position, wind-drift vector arrow, magnetic declination offset (`magDev`), and closing/relative speed.
  4. **GPS Diagnostics (`gpsInformation.ino`):** UART2 TinyGPS++ status, active coordinates, altitude, ground speed, True/Magnetic heading (`--- (STATIC)` when stationary or GPS off), satellite count, HDOP, fix age, NMEA parser sentence counters, SD card status, and exact battery voltage.
  5. **Flight Profile (`flightProfile.ino`):** Dual-trace 120-sample ring-buffer plot showing auto-scaled Altitude (`ft`, solid line) and Vertical Velocity (`ft/min`, dashed line around `0 fpm`), peak burst altitude, and estimated Time-to-Ground (`TTG`) during descent.
  6. **Multi-Sonde Traffic List (`sondeList.ino`):** Sorted table of up to 8 tracked sondes showing active target lock (`>`), callsign, altitude, 3D/2D distance, bearing, RSSI, and age, plus SD card and battery status.
* **Context-Aware Long Press (GPIO 18 3-Second Hold):**
  * **On Sonde List (`[6/6]`):** Cycles target lock across active sondes (`Sonde 1 → Sonde 2 → ... → AUTO (Latest)`), keeping background sondes logged while locking gauges onto your chosen target.
  * **On Any Other Page (`[1/6]`–`[5/6]`):** Clears active sonde history (`history[]`, `latestTelemetry`, `profileBuf[]`) and removes `/sonde_state.bin` while preserving `/flight_log.csv`.
* **MicroSD Persistence & CSV Flight Logging (`sdStorage.ino`):**
  * Uses the onboard 1-bit `SD_MMC` slot (`CLK=38`, `CMD=21`, `D0=39`) to save `/sonde_state.bin` every 15 seconds and automatically restore active sondes across reboots within the `retainCallsign` window.
  * Appends every unique received packet to `/flight_log.csv` with local RTC date/time, UTC, coordinates, altitude, velocities, RSSI, distance, and bearing.
* **Adaptive 3D / 2D Distance Calculation:** Uses 3D slant range (latitude, longitude, and altitude delta) when the sonde is above **10,000 feet**, automatically switching to 2D Haversine ground distance at or below **10,000 feet** for final approach and recovery.
* **Hybrid GPS, RTC & Battery Monitoring:**
  * Supports an external UART GPS (`TinyGPS++` on `Serial2`, configurable via `gpsInstalled`) to override fixed home coordinates and provide live speed, heading, and UTC time.
  * Syncs `ESP32Time` and the onboard **PCF85063A** battery-backed RTC (I²C `SDA = 13`, `SCL = 14`) from either live GPS UTC or incoming BLE packet timestamps (`sec_of_day * 2`) adjusted by `utcOffsetHours`.
  * Reads LiPo battery voltage on `GPIO 4` (3:1 voltage divider, averaged every 30s) to drive both the 5-bar icon and numeric `X.XXV` readouts.

---

## Hardware & Pinout

| Peripheral | Interface | ESP32-S3 GPIO Pins | Notes |
| :--- | :--- | :--- | :--- |
| **Waveshare 4.2" RLCD (ST7305)** | SPI | `MOSI=12`, `SCK=11`, `DC=5`, `CS=40`, `RST=41` | 400×300 1-bit `GFXcanvas1` buffer |
| **Onboard microSD Slot** | 1-bit SDMMC | `CLK=38`, `CMD=21`, `D0=39` | Configured via `SD_MMC.setPins(38, 21, 39)` |
| **PCF85063A Real-Time Clock** | I²C | `SDA=13`, `SCL=14` | Battery-backed onboard RTC |
| **Page / Action Button (`KEY`)** | Digital In | `GPIO 18` | Short press: next page; 3s hold: lock target / clear history |
| **Battery Voltage Monitor** | ADC | `GPIO 4` | 12-bit calibrated mV read across 3:1 divider |
| **Optional GPS Module** | UART2 | `RX=2`, `TX=3` | 38400 baud (`gpsInstalled = 1` in `Settings.ino`) |

---

## Project Structure

```text
ESP32S3_RLCD_BLE_Display/
├── ESP32S3_RLCD_BLE_Display.ino  # BLE scanner, geometry math, battery ADC, RTC/GPS sync, button router
├── types.h                       # Packed 27-byte TelemetryPacket, SondeHistory & DisplayTelemetry structs
├── Settings.ino                  # User-configurable location, timezone, magDev, GPS, speed & retention settings
├── mainDisplay.ino               # Compass rose (single/dual needle), 7-segment distance, battery & altitude view
├── skyView.ino                   # Polar elevation & wind-drift sky plot
├── gpsInformation.ino            # TinyGPS++ & NMEA diagnostic screen
├── flightProfile.ino             # 120-sample Altitude & Vertical Velocity sparkline graph
├── sondeList.ino                 # Multi-sonde traffic table & target lock selector
├── sdStorage.ino                 # 1-bit SD_MMC state persistence (/sonde_state.bin) & CSV logger (/flight_log.csv)
├── display_bsp.h / .cpp          # Waveshare ST7305 RLCD driver
├── PCF85063A-SOLDERED.h / .cpp   # PCF85063A RTC driver
├── LICENSE                       # MIT License
└── README.md                     # Project documentation
```

---

## Configuration (`Settings.ino`)

Edit `Settings.ino` before flashing to match your receiver location and setup:

```cpp
void loadSettings() {
  userUnits      = 0; // 0 = Imperial (ft, mi, mph, ft/m), 1 = Metric (m, km, km/h, m/s)
  userLatitude   = 42.127902;
  userLongitude  = -115.367621;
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
```

---

## BLE `0x3027` Packet Format (27 Bytes)

The receiver filters for BLE Manufacturer Specific Data prefixed with Company ID `0x3027` (little-endian), followed by a packed 27-byte `TelemetryPacket`:

| Field | Type | Size | Scaling / Conversion |
| :--- | :--- | :--- | :--- |
| `callsign` | `char[9]` | 9 B | Null-terminated ASCII sonde ID |
| `latitude` | `int32_t` | 4 B | `latitude / 1,000,000.0` (degrees) |
| `longitude` | `int32_t` | 4 B | `longitude / 1,000,000.0` (degrees) |
| `altitude` | `uint16_t` | 2 B | `altitude * 3.28084` (meters → feet) |
| `speed` | `uint16_t` | 2 B | `speed / 100.0` |
| `heading` | `uint8_t` | 1 B | `(heading * 360.0) / 256.0` (degrees) |
| `sec_of_day` | `uint16_t` | 2 B | `sec_of_day * 2` (unpacked UTC seconds since 00:00:00) |
| `vel_v` | `int16_t` | 2 B | `(vel_v / 100.0) * 196.85` (m/s → ft/min) |
| `vel_h` | `uint8_t` | 1 B | `(vel_h / 2.0) * 196.85` (m/s → ft/min) |

---

## Dependencies

Install the following libraries via the Arduino Library Manager (alongside your local `display_bsp`, `PCF85063A-SOLDERED`, and custom `DSEG7` font headers):

* **ESP32 Arduino Core** (provides `BLEDevice`, `BLEScan`, `Wire`, `SD_MMC`, `FS`, and `HardwareSerial`)
* **Adafruit GFX Library**
* **ESP32Time**
* **TinyGPSPlus** (`TinyGPS++`)

---

## License

This project is licensed under the **MIT License** — see the [LICENSE](LICENSE) file for details.

```text
MIT License

Copyright (c) 2026 Invisible Mountain LLC

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

*Note: Bundled third-party hardware drivers and libraries (`display_bsp`, `PCF85063A-SOLDERED`, `Adafruit_GFX`, `TinyGPS++`, and `ESP32Time`) remain under their respective original licenses.*
