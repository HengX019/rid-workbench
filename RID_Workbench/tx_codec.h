#pragma once
#include "opendroneid.h"
#include "opendroneidcn.h"
#include <math.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>

namespace lab {
enum class TxStandard : uint8_t { Astm = 0, Gb42590 = 1, Gb46750 = 2, Dual = 3 };
inline const char *txStandardName(TxStandard s) {
  switch (s) {
    case TxStandard::Astm:    return "astm";
    case TxStandard::Gb42590: return "gb42590";
    case TxStandard::Gb46750: return "gb46750";
    case TxStandard::Dual:    return "dual";
  }
  return "astm";
}
inline bool parseTxStandard(const char *s, TxStandard &out) {
  if (!s || !*s || !strcmp(s, "astm")) { out = TxStandard::Astm; return true; }
  if (!strcmp(s, "gb42590")) { out = TxStandard::Gb42590; return true; }
  if (!strcmp(s, "gb46750")) { out = TxStandard::Gb46750; return true; }
  if (!strcmp(s, "dual"))    { out = TxStandard::Dual;    return true; }
  return false;
}
// Keep the v2 layout intact so upgrading does not discard saved identities or coordinates.
struct ConfigV2 {
  uint32_t version = 2;
  char uasId[21] = "TEST-0001";
  char operatorId[21] = "TEST-OPERATOR";
  double lat = 0, lon = 0, opLat = 0, opLon = 0;
  float altitude = 30, opAltitude = 0;
  uint16_t duration = 60;
};
struct Config : ConfigV2 {
  float height = 30, speed = 0, verticalSpeed = 0, heading = 0;
  Config() { version = 3; }
};
struct TelemetryTime {
  float seconds = INV_TIMESTAMP;
  uint32_t since2019 = 0;
  uint64_t unixMs = 0;
  bool valid() const { return isfinite(seconds) && seconds >= 0 && seconds < 3600 && since2019; }
};
struct TelemetryAccuracy {
  uint8_t horiz = ODID_HOR_ACC_10_METER;
  uint8_t vert = ODID_VER_ACC_3_METER;
  uint8_t baro = ODID_VER_ACC_UNKNOWN;
  uint8_t speed = ODID_SPEED_ACC_1_METERS_PER_SECOND;
  uint8_t time = ODID_TIME_ACC_0_1_SECOND;
};
// The browser supplies UTC even when offline. Never persist or substitute uptime for UTC.
struct BroadcastClock {
  uint64_t unixMs = 0;
  uint32_t syncedAt = 0;
  mutable uint64_t lastEmittedMs = 0;
  static constexpr uint64_t MinUnixMs = 1577836800000ULL, MaxUnixMs = 4102444800000ULL;
  bool sync(uint64_t value, uint32_t now) {
    if (value < MinUnixMs || value >= MaxUnixMs) return false;
    // Preserve monotonicity if browser resyncs slightly behind an already-broadcast timestamp.
    if (lastEmittedMs && value < lastEmittedMs && (lastEmittedMs - value) < 10000ULL) {
      value = lastEmittedMs;
    } else if (lastEmittedMs && value < lastEmittedMs) {
      lastEmittedMs = 0;
    }
    unixMs = value; syncedAt = now; return true;
  }
  static TelemetryTime fromUnixMs(uint64_t utcMs) {
    if (utcMs < MinUnixMs || utcMs >= MaxUnixMs) return {};
    // Quantize down to 100 ms so Location (0.1 s past hour), System (UTC s since 2019),
    // and GB 46750 (Unix ms) share one exact epoch even across UTC hour boundaries.
    const uint64_t qMs = (utcMs / 100ULL) * 100ULL;
    TelemetryTime result;
    result.seconds = float((qMs % 3600000ULL) / 100ULL) / 10.0f;
    result.since2019 = uint32_t(qMs / 1000ULL - 1546300800ULL);
    result.unixMs = qMs;
    return result;
  }
  TelemetryTime at(uint32_t now) const {
    const uint32_t age = now - syncedAt;
    if (!unixMs || age > 86400000UL) return {};
    uint64_t utc = unixMs + age;
    if (utc < lastEmittedMs) utc = lastEmittedMs;
    lastEmittedMs = utc;
    return fromUnixMs(utc);
  }
};
// Nominal simulation accuracy classes, not measurements of this ESP32 or GNSS hardware.
constexpr float SimHorizontalAccuracyM = 10, SimVerticalAccuracyM = 3,
                SimSpeedAccuracyMps = 1, SimTimeAccuracyS = 0.1f;
// Validate UTF-8 without accepting controls, truncated sequences or surrogate codepoints.
inline bool validText(const char *s, size_t n) {
  for (size_t i = 0; i < n;) {
    uint8_t c = uint8_t(s[i]);
    if (c >= 32 && c <= 126) { ++i; continue; }
    size_t count; uint32_t code;
    if (c >= 0xC2 && c <= 0xDF) { count = 2; code = c & 31; }
    else if (c >= 0xE0 && c <= 0xEF) { count = 3; code = c & 15; }
    else if (c >= 0xF0 && c <= 0xF4) { count = 4; code = c & 7; }
    else return false;
    if (i + count > n) return false;
    for (size_t j = 1; j < count; ++j) {
      uint8_t v = uint8_t(s[i+j]); if ((v & 0xC0) != 0x80) return false;
      code = (code << 6) | (v & 63);
    }
    if ((count == 3 && code < 0x800) || (count == 4 && code < 0x10000) ||
        code > 0x10FFFF || (code >= 0xD800 && code <= 0xDFFF)) return false;
    i += count;
  }
  return true;
}
inline bool number(const char *s, double low, double high, double &out) {
  if (!s || !*s || strlen(s) > 40) return false;
  char *end;
  double d = strtod(s, &end);
  if (*end || !isfinite(d) || d < low || d > high) return false;
  out = d; return true;
}
inline bool valid(const Config &c) {
  size_t a = strnlen(c.uasId, 21), b = strnlen(c.operatorId, 21);
  return c.version == 3 && a > 0 && a <= 20 && b <= 20 &&
    validText(c.uasId, a) && validText(c.operatorId, b) &&
    isfinite(c.lat) && c.lat >= -90 && c.lat <= 90 &&
    isfinite(c.lon) && c.lon >= -180 && c.lon <= 180 &&
    isfinite(c.opLat) && c.opLat >= -90 && c.opLat <= 90 &&
    isfinite(c.opLon) && c.opLon >= -180 && c.opLon <= 180 &&
    isfinite(c.altitude) && c.altitude >= -999.5f && c.altitude <= 31767.5f &&
    isfinite(c.opAltitude) && c.opAltitude >= -999.5f && c.opAltitude <= 31767.5f &&
    isfinite(c.height) && c.height >= -999.5f && c.height <= MAX_ALT &&
    isfinite(c.speed) && c.speed >= 0 && c.speed <= MAX_SPEED_H &&
    isfinite(c.verticalSpeed) && c.verticalSpeed >= MIN_SPEED_V && c.verticalSpeed <= MAX_SPEED_V &&
    isfinite(c.heading) && c.heading >= 0 && c.heading <= MAX_DIR &&
    c.duration >= 5 && c.duration <= 600;
}
inline bool restoreConfig(const void *bytes, size_t size, Config &out) {
  if (!bytes) return false;
  Config next;
  if (size == sizeof(Config)) memcpy(&next, bytes, size);
  else if (size == sizeof(ConfigV2)) {
    ConfigV2 old; memcpy(&old, bytes, size);
    if (old.version != 2) return false;
    static_cast<ConfigV2 &>(next) = old; next.version = 3;
  } else return false;
  if (!valid(next)) return false;
  out = next; return true;
}
inline void simulatedLocation(ODID_Location_data &loc, const Config &c, const TelemetryTime &time,
                              const TelemetryAccuracy *acc = nullptr, float baroAlt = INV_ALT) {
  odid_initLocationData(&loc);
  loc.Status = c.height == 0 && c.verticalSpeed == 0 ? ODID_STATUS_GROUND : ODID_STATUS_AIRBORNE;
  loc.Latitude = c.lat; loc.Longitude = c.lon; loc.AltitudeGeo = c.altitude;
  if (isfinite(baroAlt) && baroAlt >= -999.5f && baroAlt <= 31767.5f) loc.AltitudeBaro = baroAlt;
  loc.HeightType = ODID_HEIGHT_REF_OVER_TAKEOFF; loc.Height = c.height;
  loc.Direction = c.heading == 360 ? 0 : c.heading;
  loc.SpeedHorizontal = c.speed; loc.SpeedVertical = c.verticalSpeed;
  const TelemetryAccuracy a = acc ? *acc : TelemetryAccuracy{};
  loc.HorizAccuracy = (c.lat || c.lon) ? static_cast<ODID_Horizontal_accuracy_t>(a.horiz) : ODID_HOR_ACC_UNKNOWN;
  loc.VertAccuracy = static_cast<ODID_Vertical_accuracy_t>(a.vert);
  loc.BaroAccuracy = (loc.AltitudeBaro > INV_ALT) ? static_cast<ODID_Vertical_accuracy_t>(a.baro ? a.baro : ODID_VER_ACC_10_METER) : ODID_VER_ACC_UNKNOWN;
  loc.SpeedAccuracy = static_cast<ODID_Speed_accuracy_t>(a.speed);
  loc.TimeStamp = time.valid() ? time.seconds : INV_TIMESTAMP;
  loc.TSAccuracy = time.valid() ? static_cast<ODID_Timestamp_accuracy_t>(a.time ? a.time : ODID_TIME_ACC_0_1_SECOND) : ODID_TIME_ACC_UNKNOWN;
}
inline void extractUinTail8(const char *opId, char out[9]) {
  memset(out, 0, 9);
  if (!opId) return;
  char clean[21]{};
  size_t n = 0;
  for (size_t i = 0; opId[i] && n < 20; ++i) {
    const char c = opId[i];
    if ((c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z'))
      clean[n++] = (c >= 'a' && c <= 'z') ? char(c - 32) : c;
  }
  if (!n) return;
  const size_t start = n > 8 ? n - 8 : 0;
  memcpy(out, clean + start, n - start);
  out[n - start] = 0;
}
inline DroneClass_t classifyModelForGb(const char *model) {
  if (!model || !*model) return DRONE_CLASS_LIGHT;
  if (!strncmp(model, "neo", 3) || !strncmp(model, "flip", 4) || !strncmp(model, "mini", 4))
    return DRONE_CLASS_MICRO;
  if (!strncmp(model, "matrice", 7) || !strncmp(model, "inspire", 7))
    return DRONE_CLASS_SMALL;
  return DRONE_CLASS_LIGHT;
}
inline size_t buildGb46750Payload(const Config &c, double gcsLat, double gcsLon, float gcsAlt,
                                  bool takeoffPos, const char *model, const TelemetryTime &time,
                                  uint8_t *out, size_t cap,
                                  const TelemetryAccuracy *acc = nullptr, float baroAlt = INV_ALT) {
  DroneRIDData_t gb{};
  size_t snLen = strnlen(c.uasId, 20);
  for (size_t i = 0; i < snLen; ++i) {
    uint8_t ch = uint8_t(c.uasId[i]);
    gb.sn[i] = (ch >= 0x20 && ch <= 0x7E) ? char(ch) : 'X';
  }
  gb.sn[snLen] = 0;
  extractUinTail8(c.operatorId, gb.uin);
  gb.has_op_category = true;
  gb.op_category = OP_CATEGORY_OPEN;
  gb.drone_class = classifyModelForGb(model);
  gb.gcs_pos_type = takeoffPos ? POS_TYPE_TAKEOFF : POS_TYPE_GCS;
  gb.gcs_lat = gcsLat;
  gb.gcs_lon = gcsLon;
  gb.gcs_alt = gcsAlt;
  gb.drone_lat = c.lat;
  gb.drone_lon = c.lon;
  gb.drone_alt = c.altitude;
  gb.track_angle = c.heading >= 360.0f ? 0.0f : c.heading;
  gb.ground_speed = c.speed;
  gb.has_rel_alt = true;
  gb.rel_alt = c.height;
  gb.has_v_speed = true;
  gb.vertical_speed = c.verticalSpeed;
  if (isfinite(baroAlt) && baroAlt >= -999.5f && baroAlt <= 31767.5f) {
    gb.has_pressure_alt = true;
    gb.pressure_alt = baroAlt;
  } else {
    gb.has_pressure_alt = false;
    gb.pressure_alt = c.altitude;
  }
  gb.op_status = (c.height == 0 && c.verticalSpeed == 0) ? OP_STATUS_GROUND : OP_STATUS_AIR;
  gb.coord_system = COORD_CGCS2000;
  const TelemetryAccuracy a = acc ? *acc : TelemetryAccuracy{};
  gb.horizontal_accuracy = (c.lat != 0 || c.lon != 0) ? a.horiz : 0;
  gb.vertical_accuracy = a.vert;
  gb.speed_accuracy = a.speed;
  gb.timestamp_ms = time.valid() ? time.unixMs : 0;
  gb.timestamp_accuracy = time.valid() ? (a.time ? a.time : 1) : 0;
  size_t len = 0;
  if (CN46750_RID_Encode(&gb, out, cap, &len) != RID_OK) return 0;
  return len;
}
struct Messages {
  uint8_t data[4][25]{};
  uint8_t gbData[96]{};
  size_t gbLen = 0;
  bool build(const Config &c, const TelemetryTime &time = {}, TxStandard std = TxStandard::Astm,
             const TelemetryAccuracy *acc = nullptr, float baroAlt = INV_ALT) {
    if (!valid(c)) return false;
    ODID_BasicID_data basic; odid_initBasicIDData(&basic);
    basic.UAType = ODID_UATYPE_HELICOPTER_OR_MULTIROTOR;
    basic.IDType = ODID_IDTYPE_SERIAL_NUMBER;
    memcpy(basic.UASID, c.uasId, sizeof(basic.UASID));
    ODID_Location_data loc; simulatedLocation(loc, c, time, acc, baroAlt);
    ODID_System_data system; odid_initSystemData(&system);
    system.OperatorLocationType = ODID_OPERATOR_LOCATION_TYPE_FIXED;
    system.OperatorLatitude = c.opLat; system.OperatorLongitude = c.opLon;
    system.OperatorAltitudeGeo = c.opAltitude;
    system.Timestamp = time.valid() ? time.since2019 : 0;
    ODID_OperatorID_data op; odid_initOperatorIDData(&op);
    memcpy(op.OperatorId, c.operatorId, sizeof(op.OperatorId));
    bool ok = encodeBasicIDMessage(reinterpret_cast<ODID_BasicID_encoded *>(data[0]), &basic) == ODID_SUCCESS &&
      encodeLocationMessage(reinterpret_cast<ODID_Location_encoded *>(data[1]), &loc) == ODID_SUCCESS &&
      encodeSystemMessage(reinterpret_cast<ODID_System_encoded *>(data[2]), &system) == ODID_SUCCESS &&
      encodeOperatorIDMessage(reinterpret_cast<ODID_OperatorID_encoded *>(data[3]), &op) == ODID_SUCCESS;
    if (!ok) return false;
    if (std == TxStandard::Gb42590) {
      for (size_t i = 0; i < 4; ++i) data[i][0] = uint8_t((data[i][0] & 0xF0u) | 0x01u);
    }
    gbLen = buildGb46750Payload(c, c.opLat, c.opLon, c.opAltitude, false, nullptr, time, gbData, sizeof(gbData), acc, baroAlt);
    if ((std == TxStandard::Gb46750 || std == TxStandard::Dual) && !gbLen) return false;
    return true;
  }
  void ble(uint8_t *out, uint8_t phase, uint8_t counter) const {
    const uint8_t prefix[] = {30, 0x16, 0xFA, 0xFF, 0x0D};
    memcpy(out, prefix, 5); out[5] = counter;
    memcpy(out + 6, data[phase % 4], 25);
  }
  size_t bleExt(uint8_t *out, uint8_t counter, TxStandard std) const {
    size_t pos = 0;
    if (std != TxStandard::Gb46750) {
      const uint8_t pVer = (std == TxStandard::Gb42590) ? 0xF1u : 0xF2u;
      const uint8_t adLen = uint8_t(4 + 1 + 3 + 100);
      out[pos++] = adLen; out[pos++] = 0x16; out[pos++] = 0xFA; out[pos++] = 0xFF; out[pos++] = 0x0D;
      out[pos++] = counter; out[pos++] = pVer; out[pos++] = 25; out[pos++] = 4;
      memcpy(out + pos, data, 100); pos += 100;
    }
    if ((std == TxStandard::Gb46750 || std == TxStandard::Dual) && gbLen) {
      out[pos++] = uint8_t(4 + 1 + gbLen); out[pos++] = 0x16; out[pos++] = 0xFA; out[pos++] = 0xFF; out[pos++] = 0x0D;
      out[pos++] = counter;
      memcpy(out + pos, gbData, gbLen); pos += gbLen;
    }
    return pos;
  }
  void wifi(uint8_t *out, uint8_t counter, TxStandard std = TxStandard::Astm) const {
    const uint8_t pVer = (std == TxStandard::Gb42590) ? 0xF1u : 0xF2u;
    const uint8_t prefix[] = {0xDD, 108, 0xFA, 0x0B, 0xBC, 0x0D};
    memcpy(out, prefix, 6); out[6] = counter;
    out[7] = pVer; out[8] = 25; out[9] = 4;
    memcpy(out + 10, data, 100);
  }
  size_t wifiGb(uint8_t *out, uint8_t counter) const {
    if (!gbLen) return 0;
    out[0] = 0xDD; out[1] = uint8_t(5 + gbLen);
    out[2] = 0xFA; out[3] = 0x0B; out[4] = 0xBC; out[5] = 0x0D; out[6] = counter;
    memcpy(out + 7, gbData, gbLen);
    return 7 + gbLen;
  }
};
} // namespace lab
