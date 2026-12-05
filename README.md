# ESP32-S3 RLCD Radiosonde BLE Telemetry Display

An Arduino firmware project for the **Waveshare ESP32-S3-RLCD-4.2** (400×300 reflective monochrome ST7305 display) that passively scans for custom `0x3027` BLE telemetry advertisements (27-byte radiosonde payloads), computes live navigation geometry, syncs the onboard hardware RTC, and renders four switchable views via a hardware button.

---

## Features

* **Passive BLE `0x3027` Scanner:** Decodes 27-byte manufacturer-specific telemetry frames (`callsign`, `latitude`, `longitude`, `altitude`, `speed`, `heading`, `sec_of_day`, `vel_v`, and `vel_h`) with per-callsign deduplication (`SondeHistory`) and slow-mode detection (`>= 7s`).
* **Four Switchable Display Views (GPIO 18):** Debounced falling-edge hardware interrupt cycles through four screens:
  1. **Primary BLE Telemetry (`[1/4]`):** Live/cached/stale status badge, callsign, unpacked UTC timestamp, coordinates, altitude, speeds, heading, RSSI, packet interval (`dt`), and packet age.
  2. **Main Tracker (`mainDisplay.ino`):** Compass rose with automatic single-needle (sonde bearing) or dual-needle mode (shorter sonde bearing + longer vehicle heading when moving above `movingSpeedThreshold`), 7-segment distance readout, vertical/horizontal speeds, elevation angle, altitude bar graph, and local RTC clock when waiting on packets.
  3. **SkyView Polar Plot (`skyView.ino`):** North-up (stationary) or Heading-up (moving above `movingSpeedThreshold`) polar elevation chart with 30°/60° reference rings, sonde sky position, wind-drift vector arrow, magnetic declination offset (`magDev`), and closing/relative speed.
  4. **GPS Diagnostics (`gpsInformation.ino`):** UART2 TinyGPS++ status, active coordinates, altitude, ground speed, True/Magnetic heading (`--- (STATIC)` when stationary or GPS off), satellite count, HDOP, fix age, and NMEA parser sentence counters.
* **Adaptive 3D / 2D Distance Calculation:** Uses 3D slant range (latitude, longitude, and altitude delta) when the sonde is above **10,000 feet**, automatically switching to 2D Haversine ground distance at or below **10,000 feet** for final approach and recovery.
* **Configurable Callsign Retention (`retainCallsign`):** Holds the last received sonde position, bearing, and distance on screen for a user-defined duration (default **120 minutes** / 2 hours) after packets stop arriving.
* **Hybrid GPS & Offline RTC Time Sync:**
  * Supports an external UART GPS (`TinyGPS++` on `Serial2`, configurable via `gpsInstalled`) to override fixed home coordinates and provide live speed, heading, and UTC time.
  * Syncs `ESP32Time` and the onboard **PCF85063A** battery-backed RTC (I²C `SDA = 13`, `SCL = 14`) from either live GPS UTC or incoming BLE packet timestamps (`sec_of_day * 2`) adjusted by `utcOffsetHours`.

---

## Hardware & Pinout

| Peripheral | Interface | ESP32-S3 GPIO Pins | Notes |
| :--- | :--- | :--- | :--- |
| **Waveshare 4.2" RLCD (ST7305)** | SPI | `MOSI=12`, `SCK=11`, `DC=5`, `CS=40`, `RST=41` | 400×300 1-bit `GFXcanvas1` buffer |
| **PCF85063A Real-Time Clock** | I²C | `SDA=13`, `SCL=14` | Battery-backed onboard RTC |
| **Page Switch Button (`KEY`)** | Digital In | `GPIO 18` | `INPUT_PULLUP`, falling-edge ISR (250 ms debounce) |
| **Optional GPS Module** | UART2 | `RX=2`, `TX=3` | 38400 baud (`gpsInstalled = 1` in `Settings.ino`) |

---

## Project Structure

```text
ESP32S3_RCLD_BLE_Display/
├── ESP32S3_RCLD_BLE_Display.ino  # BLE scanner, geometry math, RTC/GPS sync, page router
├── types.h                       # Packed 27-byte TelemetryPacket, SondeHistory & DisplayTelemetry structs
├── Settings.ino                  # User-configurable location, timezone, magDev, GPS & retention settings
├── mainDisplay.ino               # Compass rose (single/dual needle), 7-segment distance & altitude view
├── skyView.ino                   # Polar elevation & wind-drift sky plot
├── gpsInformation.ino            # TinyGPS++ & NMEA diagnostic screen
├── display_bsp.h / .cpp          # Waveshare ST7305 RLCD driver
├── PCF85063A-SOLDERED.h / .cpp   # PCF85063A RTC driver
└── README.md                     # Project documentation
```

---

## Configuration (`Settings.ino`)

Edit `Settings.ino` before flashing to match your receiver location and setup:

```cpp
void loadSettings() {
  userLatitude         = 43.543902;   // Fixed receiver latitude (used when GPS is off or searching)
  userLongitude        = -115.113621; // Fixed receiver longitude
  userAlt              = 3017.0;      // Fixed receiver elevation (feet)
  utcOffsetHours       = -7;          // Local timezone offset from UTC (-7 = MST, -6 = MDT)
  magDev               = -12.57;      // Magnetic declination in degrees
  retainCallsign       = 120;         // Minutes to retain last BLE telemetry after signal loss
  gpsInstalled         = 0;           // 1 = UART2 GPS installed, 0 = fixed coordinates only
  movingSpeedThreshold = 5.0;         // Speed (mph) to enable dual-needle compass & heading-up SkyView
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

* **ESP32 Arduino Core** (provides `BLEDevice`, `BLEScan`, `Wire`, and `HardwareSerial`)
* **Adafruit GFX Library**
* **ESP32Time**
* **TinyGPSPlus** (`TinyGPS++`)

---

## License

This project is licensed under the **MIT License**.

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
