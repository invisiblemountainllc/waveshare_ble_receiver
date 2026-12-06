#pragma once
#include <Arduino.h>

#pragma pack(push, 1)
struct TelemetryPacket {
  char callsign[9];
  int32_t latitude;
  int32_t longitude;
  uint16_t altitude;
  uint16_t speed;
  uint8_t heading;
  uint16_t sec_of_day;
  int16_t vel_v;
  uint8_t vel_h;
};
#pragma pack(pop)

static_assert(sizeof(TelemetryPacket) == 27, "TelemetryPacket must be exactly 27 bytes!");

struct SondeHistory {
  bool active = false;
  char callsign[9] = {0};
  uint16_t last_sec_of_day = 65535;
  int32_t last_latitude = 0;
  int32_t last_longitude = 0;
  uint32_t last_alt_ft = 0;
  int last_rssi = 0;
  uint32_t packet_count = 0;
  unsigned long last_seen_ms = 0;
  unsigned long last_unique_rx_ms = 0;
};

struct DisplayTelemetry {
  bool hasData = false;
  char callsign[9] = {0};
  uint8_t hh = 0;
  uint8_t mm = 0;
  uint8_t ss = 0;
  double lat = 0.0;
  double lon = 0.0;
  uint32_t altFt = 0;
  double speed = 0.0;
  double heading = 0.0;
  double velV = 0.0;
  double velH = 0.0;
  int rssi = 0;
  unsigned long intervalMs = 0;
  bool isSlowMode = false;
  bool isRepeatPayload = false;
  unsigned long rxMillis = 0;
};
