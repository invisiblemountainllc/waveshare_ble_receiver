# Waveshare ESP32-S3-RLCD-4.2 BLE Sonde Telemetry Display — User Manual (v1.01)

## 1. Overview
This project turns a **Waveshare ESP32-S3-RLCD-4.2** reflective LCD board into a low-power, sunlight-readable radiosonde telemetry receiver and chase display. It listens for custom `0x3027` BLE manufacturer advertisement frames (such as those broadcast by a Raspberry Pi running `autorx`), computes live 2D/3D bearing, elevation, and distance to the sonde, logs flight telemetry to an SD card, and manages battery life with configurable deep sleep cycles.

---

## 2. Hardware Controls & Pinout

### Physical Buttons

| Button | Function |
| :--- | :--- |
| **Left Button (GPIO 18) — Short Press** | Cycles forward through all enabled display pages. |
| **Left Button (GPIO 18) — Hold 3 Seconds** | **On Sonde List Page:** Cycles target lock across tracked sondes (`[LOCK]` -> next sonde -> `[AUTO]`).<br>**On Any Other Page:** Clears all tracked sonde history and deletes `/sonde_state.bin` from the SD card. |
| **Left Button (GPIO 18) — During Deep Sleep** | Immediately wakes the display from deep sleep and restores the last active page. |
| **Middle Button (Power)** | Powers the board on when completely powered off. |

### Onboard & External Pin Mapping

| Peripheral | Interface | Pin(s) | Notes |
| :--- | :--- | :--- | :--- |
| **4.2" RLCD (400x300)** | SPI | MOSI `12`, SCK `11`, DC `5`, CS `40`, RST `41` | 1-bit monochrome reflective display |
| **PCF85063A RTC** | I2C | SDA `13`, SCL `14` | Battery-backed hardware real-time clock |
| **SHTC3 Temp/Humidity** | I2C (`0x70`) | SDA `13`, SCL `14` | Polled every 30s only while viewing Local Clock |
| **MicroSD Card** | SD_MMC (1-bit) | CLK `38`, CMD `21`, D0 `39` | Must be formatted as **FAT32** |
| **Battery Voltage Sense** | ADC | GPIO `4` | 3:1 voltage divider (`BAT_DIVIDER_RATIO = 3.0`) |
| **External GPS (Optional)** | UART2 | RX `3`, TX `2`, Power `1` | GPIO `1` drives P-Channel MOSFET (`LOW` = ON) |

---

## 3. Display Pages
Use a short press on the **Left Button (GPIO 18)** to cycle through active pages. Any page can be enabled or disabled in `Settings.ino` or `/settings.txt`.

1. **Primary Telemetry (`PAGE_PRIMARY`)**
   * Displays the active sonde callsign, packet status badge (`RX LIVE`, `SLOW >=7s`, `LAST KNOWN`, or `EXPIRED`), RTC sync source (`RTC:HW`, `RTC:BLE`, or `RTC:GPS`), UTC timestamp, `[CACHED]` or `[GPS FIX]` indicator, and battery voltage.
   * Shows Latitude, Longitude, Altitude, and a large 7-segment **Distance** readout (`DIST (mi)` or `DIST (km)`)—automatically switching between **3D slant distance** above 10,000 ft and **2D ground distance** at or below 10,000 ft.
   * Bottom rows show ground speed, heading, vertical velocity (`Vv`), horizontal velocity (`Vh`), RSSI, packet interval (`dt`), and packet age.
2. **Main Chase Display (`PAGE_MAIN_DISPLAY`)**
   * Features a compass rose with automatic single/dual-needle switching: when stationary, a single needle points to the sonde's bearing; when moving above `movingSpeedThreshold` with an active GPS fix, a shorter circle-tipped needle points to the sonde while a longer triangle needle shows your vehicle's driving heading.
   * Displays large 7-segment distance, vertical/horizontal speeds, elevation angle, altitude bar graph, and peak/burst altitude.
   * When no sonde is active, switches the lower section to a large 12-hour RTC clock and GPS status readout.
3. **SkyView / Driving Rose (`PAGE_SKY_VIEW`)**
   * **Stationary Mode:** Displays a magnetic/true north compass with 30° and 60° elevation rings, plotting the sonde's position in the sky along with a wind-drift direction arrow.
   * **Moving Mode:** Rotates the rose to `Ahead / Right / Behind / Left` relative to your driving heading.
   * Shows large 7-segment **Bearing/Heading**, **Distance**, and **Relative Closing Speed** (negative values indicate you are closing distance on the sonde).
4. **GPS Diagnostics (`PAGE_GPS_INFO`)**
   * Shows whether the receiver is using fixed coordinates (`GPS OFF`) or a live UART GPS module (`GPS FIX` / `NO FIX...`), along with coordinates, altitude, speed, true/magnetic heading, satellite count, HDOP, fix age, and NMEA checksum counts.
5. **Flight Profile (`PAGE_FLIGHT_PROFILE`)**
   * Plots **Altitude** (solid line) and **Vertical Velocity** (dashed line) across up to 120 samples in either full-flight auto-decimation mode (`[FULL]`) or a rolling window (`[ROLL]`).
   * Footer displays live altitude, vertical speed, sample time span, and **Estimated Touchdown Time** during descent.
6. **Sonde List (`PAGE_SONDE_LIST`)**
   * Lists up to 8 tracked sondes within `retainCallsign` minutes, sorted by most recently heard, showing callsign, altitude, distance, bearing, RSSI, and age.
   * Hold the left button for **3 seconds** on this page to lock onto a specific sonde (`[LOCK]`) so other nearby beacons do not steal display focus, or cycle back to `[AUTO]`.
7. **Local Clock (`PAGE_RTC_CLOCK`)**
   * Displays local time in large 7-segment digits (`HH:MM` and `:SS`), the calendar date (`YYYY-MM-DD`), UTC offset, RTC sync source (`RTC:HW`, `RTC:BLE`, or `RTC:GPS`), and ambient temperature (`°F` and `°C`) and relative humidity (`%`) from the onboard SHTC3 sensor.

---

## 4. SD Card Configuration & Logging
Insert a **FAT32-formatted** microSD card before powering on to enable automatic logging and runtime configuration:

* **`/settings.txt` (Runtime Configuration):**
  * If `/settings.txt` does not exist on the card at boot, the firmware automatically generates a commented template populated with your `Settings.ino` defaults.
  * When `/settings.txt` is present on boot, its values override `Settings.ino` and the display briefly flashes an **`SD CFG`** badge in the bottom-right corner.
* **`/flight_log.csv` (Telemetry Log):**
  * Automatically appends every unique received sonde packet with local date/time, UTC time, callsign, coordinates, altitude, velocities, RSSI, distance, and bearing.
* **`/sonde_state.bin` (Session Persistence):**
  * Periodically saves active sonde history and flight profile state so data survives deep sleep cycles or brief reboots within the `retainCallsign` window.

### `/settings.txt` Reference
```ini
# --- Units, Station Location & Time ---
userUnits = 0                 # 0 = Imperial (ft, mi, mph, ft/m), 1 = Metric (m, km, km/h, m/s)
userLatitude = 43.543902      # Fixed station latitude (used when GPS is off or has no fix)
userLongitude = -116.113621   # Fixed station longitude
userAlt = 3017.0              # Fixed station altitude in feet
utcOffsetHours = -7           # Local timezone offset from UTC (e.g., -7 MST, -6 MDT)
magDev = -12.57               # Magnetic declination in degrees (0.0 for True North)

# --- Sonde Tracking & Power ---
retainCallsign = 60           # Minutes to retain sonde data after last packet
initialBootTimeout = 5        # Minutes to stay awake on boot before deep sleep if no signal
deepSleepMode = 10            # Minutes between wakeups in deep sleep (0 = disabled)
movingSpeedThreshold = 5.0    # Speed in mph to enable dual-needle / driving mode
profileFullFlight = 1         # 1 = full-flight auto-compress, 0 = 120-sample rolling window
bleRtcMinMoveMeters = 15.0    # Minimum sonde movement (meters) over 1 min to sync RTC via BLE

# --- Display Page Toggles (true / false) ---
enablePagePrimary = true
enablePageMainDisplay = true
enablePageSkyView = true
enablePageGpsInfo = true
enablePageFlightProfile = true
enablePageSondeList = true
enablePageRtcClock = true

# --- Startup Default Page ---
# Options: PAGE_PRIMARY, PAGE_MAIN_DISPLAY, PAGE_SKY_VIEW,
#          PAGE_GPS_INFO, PAGE_FLIGHT_PROFILE, PAGE_SONDE_LIST, PAGE_RTC_CLOCK
defaultPage = PAGE_PRIMARY

# --- Hardware GPS Module ---
gpsInstalled = 0              # 1 = external UART GPS installed, 0 = disabled
gpsBaud = 38400               # GPS baud rate (9600 or 38400)
gpsRxPin = 3
gpsTxPin = 2
gpsPowerPin = 1               # P-Channel MOSFET gate pin (-1 if not used)
```

---

## 5. USB Serial Commands (`115200` Baud)
Connect the board via USB and open a Serial Monitor at **115200 baud** (with **Newline** line ending) to run maintenance commands:

| Command | Description |
| :--- | :--- |
| `SYNC RTC YYYY-MM-DD HH:MM:SS` | Sets both the ESP32 internal clock and the battery-backed PCF85063A RTC to the specified local date and time (e.g., `SYNC RTC 2026-12-07 15:05:00`). |
| `SYNC RTC` | Prints the current RTC date/time and usage syntax. |
| `SHOW SETTINGS` | Prints all active configuration values and indicates whether they came from `Settings.ino` or `/settings.txt`. |
| `SAVE SETTINGS` | Writes all currently active settings in RAM out to `/settings.txt` on the SD card. |
| `RELOAD SETTINGS` | Re-mounts the SD card, reloads `/settings.txt`, re-initializes GPS if changed, and prints the updated configuration without rebooting. |

---

## 6. RTC Synchronization & Deep Sleep Behavior

### Clock Priority & Live Movement Guard
1. **`RTC:GPS` (Highest Priority):** When `gpsInstalled = 1` and a valid 3D fix is active, GPS UTC time continuously keeps the local clock and hardware RTC accurate.
2. **`RTC:BLE` (Movement-Verified):** When no GPS fix is active, incoming BLE packets will only sync the RTC if the tracked sonde's coordinates move by at least `bleRtcMinMoveMeters` over a **1-minute observation window**. This prevents static or cached test beacons from overwriting the clock. Automatic midnight rollover advances the calendar date when crossing `23:59` -> `00:00`.
3. **`RTC:HW` (Fallback):** On boot without GPS or moving BLE packets, time is loaded from the battery-backed PCF85063A chip.

### Deep Sleep Power Saving
* When `deepSleepMode > 0` and no packets are heard for `initialBootTimeout` minutes (or `retainCallsign` minutes after a flight ends), the board saves state to SD, stamps **`SLEEPING`** in the bottom-right corner, powers down BLE and the GPS MOSFET, and enters deep sleep.
* Every `deepSleepMode` minutes, the board wakes briefly (displaying **`SCAN #X`**) to listen for 12 seconds (`WAKE_BLE_SCAN_SEC`) for active `0x3027` beacons. If a beacon is heard, it wakes the full system; otherwise, it returns to sleep.

---

## 7. Arduino IDE Build Settings
Before compiling and uploading to the **Waveshare ESP32-S3-RLCD-4.2**, verify these exact settings under **Tools**:
* **Board:** `ESP32S3 Dev Module`
* **USB CDC On Boot:** `Enabled`
* **Flash Mode:** `QIO 80MHz`
* **Flash Size:** `16MB (128Mb)`
* **Partition Scheme:** `16M Flash (3MB APP/9.9MB FATFS)`
* **PSRAM:** `OPI PSRAM`
