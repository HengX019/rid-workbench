#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <math.h>
#include "tx_codec.h"
#include "opendroneidcn.h"

// ASTM F3411/OpenDroneID receive-side subset. Wire offsets cross-checked against
// https://github.com/opendroneid/opendroneid-core-c (see README for revision).
namespace rid {
constexpr size_t MessageSize = 25;
constexpr size_t MaxPayload = 256;
// Protocol: 0 ASTM, 1 GB 46750, 2 DJI DroneID.
// Transport: 0 legacy BLE, 1 BLE 5, 2 Beacon, 3 NAN, 4 DJI Wi-Fi IE.
constexpr size_t MaxDevices = 50;
constexpr double DjiRadScale = 174532.92519943295; // (pi / 180) * 1e7
struct Frame {
  uint8_t mac[6];
  uint8_t source; // 0 BLE, 1 Wi-Fi
  uint8_t protocol, transport, channel, phy;
  int8_t rssi;
  uint16_t length;
  uint32_t received;
  bool hasCounter = false;
  uint8_t counter = 0;
  uint8_t oui[3]{};
  char ssid[33]{};
  uint8_t payload[MaxPayload];
};
// Keep each explicitly identified ground position and its own receive time/datum.
// A takeoff or home point is never inferred from an operator or aircraft coordinate.
struct GroundPosition {
  double lat = 0, lon = 0;
  uint32_t seen = 0;
  uint8_t coordSystem = 255;
  bool received = false, valid = false;
};
struct Device {
  uint8_t mac[6], source, type, idType, protocol, transport, channel, phy, operatorLocationType;
  uint8_t sourceMask = 0;    // bit 0: BLE, bit 1: Wi-Fi (3 => Wi-Fi + BLE)
  uint8_t protocolMask = 0;  // bit 0: ASTM, bit 1: GB 46750, bit 2: DJI DroneID
  uint8_t transportMask = 0; // bits 0..4 match Transport enum
  uint8_t astmVersionMask = 0; // bit 0: F3411-19 (0xF0), bit 1: GB 42590/F3411-20 (0xF1), bit 2: F3411-22a (0xF2), bit 3: v3+
  uint8_t bleMac[6]{}, wifiMac[6]{};
  bool hasBleMac = false, hasWifiMac = false;
  uint32_t firstSeen = 0;
  uint32_t bleLastSeen = 0, wifiLastSeen = 0;
  uint32_t blePackets = 0, wifiPackets = 0;
  int8_t bleRssi = -127, wifiRssi = -127;
  uint8_t wifiChannel = 0, blePhy = 0;
  bool hasCounter = false, hasOui = false;
  uint8_t lastCounter = 0;
  uint8_t bleTypeCounter[7]{};
  uint8_t bleCounterMask = 0;
  uint8_t wifiProtoCounter[3]{};
  uint8_t wifiCounterMask = 0;
  uint32_t counterGaps = 0;
  uint8_t oui[3]{};
  char ssid[33]{};
  uint8_t gbFlags[3]{};
  uint8_t djiVersion = 0;
  uint16_t djiStateInfo = 0;
  bool hasDjiTimestamp = false;
  uint64_t djiTimestampMs = 0;
  DroneRIDData_t cn{};
  bool hasGcsAltitude = false;
  bool hasSpeed=false,hasHeading=false,hasVerticalSpeed=false,hasRelativeAltitude=false,hasPressureAltitude=false;
  float speed=0,heading=0,verticalSpeed=0,relativeAltitude=0,pressureAltitude=0;
  bool hasHeightField = false;
  uint8_t heightRef = 0; // 0 Over Takeoff, 1 Over Ground (AGL)
  float rawHeight = 0;
  bool accuracyReceived = false;
  uint8_t horizAcc = 0, vertAcc = 0, baroAcc = 0, speedAcc = 0, timeAcc = 0;
  bool hasLocTimestamp = false;
  float locTimestampS = 0;
  uint8_t flightStatus=0,cnVersion=0;
  uint32_t cnPackets=0;
  int8_t rssi = -127;
  uint32_t lastSeen = 0, packets = 0, locationSeen = 0, systemSeen = 0;
  char uasId[41]{}, secondaryId[41]{}, operatorId[21]{};
  uint8_t secondaryIdType = 0, operatorIdType = 0;
  bool operatorIdReceived = false;
  char selfDescription[24]{};
  uint8_t uaType=0,selfDescriptionType=0;
  uint8_t messageMask=0;uint32_t messageCounts[6]{};
  bool uaTypeReceived=false,selfIdReceived=false;
  bool hasOperatorAltitude = false;
  float operatorAltitude = 0;
  uint16_t areaCount = 0, areaRadius = 0;
  bool hasAreaCeiling = false, hasAreaFloor = false;
  float areaCeiling = 0, areaFloor = 0;
  uint8_t classificationType = 0, categoryCode = 0, classCode = 0;
  bool hasSystemTimestamp = false;
  uint32_t systemTimestamp = 0;
  bool authReceived = false, authPage0Received = false;
  uint8_t authType = 0, authPageCount = 0, authLength = 0, authPreviewLen = 0;
  uint16_t authPagesMask = 0;
  uint32_t authTimestamp = 0;
  uint8_t authPreview[16]{};
  uint8_t lastRaw[64]{};
  uint8_t lastRawLen = 0;
  uint16_t lastRawTotal = 0;
  double lat = 0, lon = 0, opLat = 0, opLon = 0;
  GroundPosition operatorPosition{}, takeoffPosition{}, homePosition{};
  float altitude = 0;
  bool hasLocation = false, hasAltitude = false, hasOperatorLocation = false, locationReceived = false, systemReceived = false;
};
inline void groundPosition(Device &d, uint8_t type, double lat, double lon,
                           bool valid, uint32_t now, uint8_t crs) {
  if (type > 2) return;
  GroundPosition &p = type == 0 ? d.takeoffPosition : d.operatorPosition;
  p.lat = lat; p.lon = lon; p.valid = valid; p.received = true;
  p.seen = now; p.coordSystem = crs;
}
inline void homePosition(Device &d, double lat, double lon,
                         bool valid, uint32_t now, uint8_t crs) {
  d.homePosition.lat = lat; d.homePosition.lon = lon;
  d.homePosition.valid = valid; d.homePosition.received = true;
  d.homePosition.seen = now; d.homePosition.coordSystem = crs;
}
inline uint16_t u16(const uint8_t *p) {
  return uint16_t(p[0]) | (uint16_t(p[1]) << 8);
}
inline int16_t i16(const uint8_t *p) {
  uint16_t raw = u16(p);
  int16_t out;
  memcpy(&out, &raw, sizeof(out));
  return out;
}
inline int32_t i32(const uint8_t *p) {
  uint32_t raw = uint32_t(p[0]) | (uint32_t(p[1]) << 8) |
                 (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
  int32_t out;
  memcpy(&out, &raw, sizeof(out));
  return out;
}
inline uint64_t u64(const uint8_t *p) {
  uint64_t out = 0;
  for (int i = 0; i < 8; ++i) out |= uint64_t(p[i]) << (8 * i);
  return out;
}
inline bool position(int32_t lat, int32_t lon) {
  return lat >= -900000000 && lat <= 900000000 &&
         lon >= -1800000000 && lon <= 1800000000 && (lat != 0 || lon != 0);
}
inline void textId(char *out, const uint8_t *in) {
  size_t n = 0; while (n < 20 && in[n]) ++n;
  if (lab::validText(reinterpret_cast<const char *>(in), n)) memcpy(out, in, n);
  else for (size_t i = 0; i < n; ++i) out[i] = in[i] >= 32 && in[i] < 127 ? char(in[i]) : '?';
  out[n] = 0;
}

inline bool validSingle(const uint8_t *p, size_t n) {
  return n == MessageSize && (p[0] >> 4) <= 5;
}
inline bool validPayload(const uint8_t *p, size_t n) {
  if (!p || !n) return false;
  if ((p[0] >> 4) != 15) return validSingle(p, n);
  if (n < 3 || p[1] != MessageSize || p[2] == 0 || p[2] > 9 ||
      n != 3 + size_t(p[2]) * MessageSize) return false;
  for (uint8_t i = 0; i < p[2]; ++i)
    if (!validSingle(p + 3 + size_t(i) * MessageSize, MessageSize)) return false;
  return true;
}
// Bounded header/flag validation before looking inside vendor-specific containers.
inline size_t cnPacketSize(const uint8_t *p, size_t n) {
  if (!p || n < 6 || p[0] != 0xFF || (p[1] & 0xE0) != 0x20 || !p[2] || p[2] > 200) return 0;
  size_t flags = 0;
  do { if (flags >= 16 || 3 + flags >= n) return 0; } while (p[3 + flags++] & 1);
  if (flags < 3 || (p[3] & 0xDE) != 0xDE || (p[4] & 0xE4) != 0xE4 || (p[5] & 0xFE) != 0xFE) return 0;
  static const uint8_t lengths[21] = {20,8,1,1,1,8,2,8,2,2,2,1,2,2,1,1,1,1,1,6,1};
  size_t known = 0;
  for (size_t i=0; i<21; ++i) if (p[3+i/7] & (0x80 >> (i%7))) known += lengths[i];
  if (known > p[2] || (flags == 3 && known != p[2])) return 0;
  size_t total = 3 + flags + p[2];
  return total <= n && total <= MaxPayload ? total : 0;
}
// GB table 3 permits NULL registration and high-side NULL padding of legacy
// identifiers. Normalize padding without accepting embedded-NUL suffix data.
inline bool normalizeCnText(char *text,size_t capacity,bool required) {
  size_t first=0;while(first<capacity-1 && !text[first])++first;
  size_t end=first;while(end<capacity-1 && text[end])++end;
  for(size_t i=end;i<capacity-1;++i)if(text[i])return false;
  if(first==end){text[0]=0;return !required;}
  memmove(text,text+first,end-first);text[end-first]=0;return true;
}
inline bool validCn(const uint8_t *p, size_t n, DroneRIDData_t &data) {
  return cnPacketSize(p,n)==n && n && CN46750_RID_Decode(p,n,&data,nullptr)>=RID_OK &&
    normalizeCnText(data.sn,sizeof(data.sn),true) && normalizeCnText(data.uin,sizeof(data.uin),false);
}
inline bool cnPosition(const uint8_t *p) {
  int32_t lon=i32(p), lat=i32(p+4);
  return lon != -1 && lat != -1 && lat >= -900000000 && lat <= 900000000 && lon >= -1800000000 && lon <= 1800000000;
}
inline void decodeCn(Device &d, const Frame &f, const DroneRIDData_t &cn) {
  d.cn=cn; d.type=255; d.idType=1;
  if (f.length >= 6) { d.gbFlags[0] = f.payload[3]; d.gbFlags[1] = f.payload[4]; d.gbFlags[2] = f.payload[5]; }
  memcpy(d.uasId,cn.sn,21);
  if (cn.uin[0] && !d.secondaryId[0]) {
    memcpy(d.secondaryId, cn.uin, sizeof(cn.uin));
    d.secondaryIdType = 2; // CAA / CAAC registration tail
  }
  d.lat=cn.drone_lat; d.lon=cn.drone_lon; d.opLat=cn.gcs_lat; d.opLon=cn.gcs_lon;
  size_t flags=0; while (f.payload[3+flags++] & 1) {}
  const uint8_t *gcs=f.payload+3+flags+30+((f.payload[3]&0x20)?1:0);
  const uint8_t *uav=gcs+10;
  d.hasOperatorLocation=cnPosition(gcs); d.hasLocation=cnPosition(uav);
  groundPosition(d, uint8_t(cn.gcs_pos_type) <= 1 ? uint8_t(cn.gcs_pos_type) : 255,
                 d.opLat, d.opLon, d.hasOperatorLocation, f.received, uint8_t(cn.coord_system));
  d.hasGcsAltitude=u16(gcs+8)!=0;
  if (d.hasGcsAltitude) { d.hasOperatorAltitude = true; d.operatorAltitude = cn.gcs_alt; }
  const uint8_t *alt=uav+12+((f.payload[4]&0x10)?2:0)+((f.payload[4]&0x08)?1:0);
  d.hasAltitude=u16(alt)!=0; d.altitude=cn.drone_alt;
  d.hasSpeed=u16(uav+10)!=0xFFFF;d.speed=cn.ground_speed;
  d.hasHeading=u16(uav+8)!=0xFFFF;d.heading=cn.track_angle;
  const uint8_t *optional=uav+12;
  d.hasRelativeAltitude=cn.has_rel_alt && u16(optional)!=0;d.relativeAltitude=cn.rel_alt;
  if (d.hasRelativeAltitude) { d.hasHeightField = true; d.heightRef = 0; d.rawHeight = cn.rel_alt; }
  if(cn.has_rel_alt)optional+=2;
  d.hasVerticalSpeed=cn.has_v_speed && *optional!=0xFF;d.verticalSpeed=cn.vertical_speed;
  if(cn.has_v_speed)++optional;
  d.hasPressureAltitude=cn.has_pressure_alt && u16(optional+2)!=0;d.pressureAltitude=cn.pressure_alt;
  d.accuracyReceived = true;
  d.horizAcc = cn.horizontal_accuracy;
  d.vertAcc = cn.vertical_accuracy;
  d.speedAcc = cn.speed_accuracy;
  d.timeAcc = cn.timestamp_accuracy;
  if (cn.has_op_category) { d.classificationType = 2; d.categoryCode = uint8_t(cn.op_category); }
  d.classCode = uint8_t(cn.drone_class);
  d.flightStatus=uint8_t(cn.op_status);d.cnVersion=f.payload[1]&31;++d.cnPackets;
  d.locationReceived=d.systemReceived=true; d.locationSeen=d.systemSeen=f.received;
}
inline void formatBasicIdValue(uint8_t idType, const uint8_t *in, char out[41]) {
  if (idType == 1 || idType == 2) {
    textId(out, in);
    return;
  }
  static const char hex[] = "0123456789ABCDEF";
  bool nonZero = false;
  for (size_t i = 0; i < 20; ++i) {
    if (in[i]) nonZero = true;
    out[2 * i] = hex[in[i] >> 4];
    out[2 * i + 1] = hex[in[i] & 15];
  }
  out[nonZero ? 40 : 0] = 0;
}
inline void decode(Device &d, const uint8_t *m, uint32_t now) {
  d.type = m[0] >> 4;
  const uint8_t pVer = m[0] & 0x0Fu;
  d.astmVersionMask |= uint8_t(1u << (pVer < 3 ? pVer : 3));
  if(d.type<=5){d.messageMask|=uint8_t(1u<<d.type);++d.messageCounts[d.type];}
  if (d.type == 0) {
    d.uaType=m[1]&15;d.uaTypeReceived=true;
    const uint8_t idType = m[1] >> 4;
    if (idType == 0) return;
    char incoming[41]{};
    formatBasicIdValue(idType, m + 2, incoming);
    if (!incoming[0]) return;
    if (!d.uasId[0]) {
      d.idType = idType;
      memcpy(d.uasId, incoming, sizeof(d.uasId));
    } else if (idType == 1 && d.idType != 1) {
      // Promote non-serial primary ID to secondary slot and keep serial as primary.
      memcpy(d.secondaryId, d.uasId, sizeof(d.secondaryId));
      d.secondaryIdType = d.idType;
      d.idType = 1;
      memcpy(d.uasId, incoming, sizeof(d.uasId));
    } else if (idType == 1 && d.idType == 1) {
      if (strcmp(incoming, d.uasId) != 0) {
        d.selfDescription[0] = 0;
        d.selfIdReceived = false;
        memcpy(d.uasId, incoming, sizeof(d.uasId));
      }
    } else if (strcmp(incoming, d.uasId) != 0) {
      // Preserve dual-slot Basic ID (e.g. CAA Registration ID or UTM Session UUID).
      memcpy(d.secondaryId, incoming, sizeof(d.secondaryId));
      d.secondaryIdType = idType;
    }
  } else if (d.type == 1) {
    int32_t lat = i32(m + 5), lon = i32(m + 9);
    // Keep wire telemetry from compatible domestic firmware, independently of
    // GNSS coordinate validity. Do not replace invalid sentinels with zero.
    ODID_Location_encoded encoded{};memcpy(&encoded,m,MessageSize);
    ODID_Location_data location{};
    if(decodeLocationMessage(&location,&encoded)==ODID_SUCCESS){
      d.hasHeading=location.Direction>=0 && location.Direction<=MAX_DIR;d.heading=location.Direction;
      d.hasSpeed=location.SpeedHorizontal>=MIN_SPEED_H && location.SpeedHorizontal<=MAX_SPEED_H;d.speed=location.SpeedHorizontal;
      d.hasVerticalSpeed=location.SpeedVertical>=MIN_SPEED_V && location.SpeedVertical<=MAX_SPEED_V;d.verticalSpeed=location.SpeedVertical;
      // Height relative to ground is not a takeoff-relative altitude.
      d.hasHeightField = u16(m + 17) != 0;
      d.heightRef = uint8_t(location.HeightType);
      d.rawHeight = location.Height;
      d.hasRelativeAltitude=d.hasHeightField && location.HeightType==ODID_HEIGHT_REF_OVER_TAKEOFF;d.relativeAltitude=location.Height;
      d.hasPressureAltitude=u16(m+13)!=0;d.pressureAltitude=location.AltitudeBaro;
      d.flightStatus=uint8_t(location.Status);
      d.accuracyReceived = true;
      d.horizAcc = uint8_t(location.HorizAccuracy);
      d.vertAcc = uint8_t(location.VertAccuracy);
      d.baroAcc = uint8_t(location.BaroAccuracy);
      d.speedAcc = uint8_t(location.SpeedAccuracy);
      d.timeAcc = uint8_t(location.TSAccuracy);
      if (u16(m + 21) != 0xFFFF && location.TimeStamp >= 0.0f && location.TimeStamp < 3600.0f) {
        d.hasLocTimestamp = true;
        d.locTimestampS = location.TimeStamp;
      }
    }
    d.locationReceived = true;
    d.locationSeen = now;
    d.hasLocation = position(lat, lon);
    d.lat = double(lat) / 1e7;
    d.lon = double(lon) / 1e7;
    d.hasAltitude = u16(m + 15) != 0;
    d.altitude = float(u16(m + 15)) * 0.5f - 1000.0f;
  } else if (d.type == 2) {
    ODID_Auth_encoded enc{}; memcpy(&enc, m, MessageSize);
    ODID_Auth_data auth{};
    if (decodeAuthMessage(&auth, &enc) == ODID_SUCCESS) {
      d.authReceived = true;
      d.authType = uint8_t(auth.AuthType);
      if (auth.DataPage < 16) d.authPagesMask |= uint16_t(1u << auth.DataPage);
      if (auth.DataPage == 0) {
        d.authPage0Received = true;
        d.authPageCount = uint8_t(auth.LastPageIndex + 1);
        d.authLength = auth.Length;
        d.authTimestamp = auth.Timestamp;
        const uint8_t cap = auth.Length && auth.Length < 16 ? auth.Length : 16;
        memcpy(d.authPreview, auth.AuthData, cap);
        d.authPreviewLen = cap;
      }
    }
  } else if (d.type == 3) {
    d.selfIdReceived=true;d.selfDescriptionType=m[1];
    size_t n=0;while(n<23 && m[n+2])++n;
    if(lab::validText(reinterpret_cast<const char *>(m+2),n))memcpy(d.selfDescription,m+2,n);
    else for(size_t i=0;i<n;++i)d.selfDescription[i]=m[i+2]>=32 && m[i+2]<127?char(m[i+2]):'?';
    d.selfDescription[n]=0;
  } else if (d.type == 4) {
    int32_t lat = i32(m + 2), lon = i32(m + 6);
    d.operatorLocationType = m[1] & 3;
    d.systemReceived = true;
    d.systemSeen = now;
    d.hasOperatorLocation = position(lat, lon);
    d.opLat = double(lat) / 1e7;
    d.opLon = double(lon) / 1e7;
    groundPosition(d, d.operatorLocationType, d.opLat, d.opLon,
                   d.hasOperatorLocation, now, 0);
    ODID_System_encoded enc{}; memcpy(&enc, m, MessageSize);
    ODID_System_data sys{};
    if (decodeSystemMessage(&sys, &enc) == ODID_SUCCESS) {
      d.hasOperatorAltitude = u16(m + 18) != 0;
      d.operatorAltitude = sys.OperatorAltitudeGeo;
      d.areaCount = sys.AreaCount;
      d.areaRadius = sys.AreaRadius;
      d.hasAreaCeiling = u16(m + 13) != 0;
      d.areaCeiling = sys.AreaCeiling;
      d.hasAreaFloor = u16(m + 15) != 0;
      d.areaFloor = sys.AreaFloor;
      d.classificationType = uint8_t(sys.ClassificationType);
      d.categoryCode = uint8_t(sys.CategoryEU);
      d.classCode = uint8_t(sys.ClassEU);
      if (sys.Timestamp != 0) { d.hasSystemTimestamp = true; d.systemTimestamp = sys.Timestamp; }
    }
  } else if (d.type == 5) {
    d.operatorIdReceived = true;
    d.operatorIdType = m[1];
    textId(d.operatorId, m + 2);
  }
}
inline bool djiCoordValid(int32_t rawLat, int32_t rawLon, double &lat, double &lon) {
  lat = double(rawLat) / DjiRadScale;
  lon = double(rawLon) / DjiRadScale;
  return isfinite(lat) && isfinite(lon) &&
         fabs(lat) <= 90.0 && fabs(lon) <= 180.0 &&
         (fabs(lat) > 1e-5 || fabs(lon) > 1e-5);
}
inline bool validDjiDroneId(const uint8_t *p, size_t n) {
  if (!p || n < 53 || n > MaxPayload) return false;
  const uint8_t ver = p[0];
  if (ver == 1) { if (n < 53) return false; }
  else if (ver == 2) { if (n < 65) return false; }
  else return false;
  // Serial number is 16 bytes at p[5..20], ASCII null-padded; require >= 4 printable chars.
  size_t len = 0;
  while (len < 16 && p[5 + len] != 0) {
    const uint8_t c = p[5 + len];
    if (c < 0x20 || c > 0x7E) return false;
    ++len;
  }
  return len >= 4;
}
inline void decodeDjiDroneId(Device &d, const Frame &f) {
  const uint8_t *p = f.payload;
  const uint8_t ver = p[0];
  const uint16_t stateInfo = u16(p + 3);
  d.type = 254;
  d.idType = 1;
  d.djiVersion = ver;
  d.djiStateInfo = stateInfo;
  size_t snLen = 0;
  while (snLen < 16 && p[5 + snLen] != 0) ++snLen;
  while (snLen > 0 && p[5 + snLen - 1] == ' ') --snLen;
  memcpy(d.uasId, p + 5, snLen);
  d.uasId[snLen] = 0;

  double lat = 0, lon = 0;
  const int32_t rawLon = i32(p + 21), rawLat = i32(p + 25);
  d.locationReceived = true;
  d.locationSeen = f.received;
  if (djiCoordValid(rawLat, rawLon, lat, lon)) {
    d.hasLocation = true;
    d.lat = lat;
    d.lon = lon;
  }
  d.flightStatus = (stateInfo & 0x0020u) ? 2 : 1;

  if (ver == 1) {
    const float altM = float(i16(p + 29)) * 0.1f;
    const float hgtM = float(i16(p + 31)) * 0.1f;
    d.hasAltitude = (stateInfo & 0x0080u) != 0;
    d.altitude = altM;
    d.hasRelativeAltitude = (stateInfo & 0x0100u) != 0;
    d.relativeAltitude = hgtM;
    if (d.hasRelativeAltitude) { d.hasHeightField = true; d.heightRef = 0; d.rawHeight = hgtM; }
    const float vn = float(i16(p + 33)) * 0.01f;
    const float ve = float(i16(p + 35)) * 0.01f;
    const float vu = float(i16(p + 37)) * 0.01f;
    d.hasSpeed = true; d.speed = hypotf(vn, ve);
    d.hasVerticalSpeed = true; d.verticalSpeed = vu;
    float yaw = float(i16(p + 43)) * 0.01f;
    yaw = fmodf(yaw, 360.0f); if (yaw < 0.0f) yaw += 360.0f;
    d.hasHeading = true; d.heading = yaw;
    double hLat = 0, hLon = 0;
    if (djiCoordValid(i32(p + 49), i32(p + 45), hLat, hLon)) {
      homePosition(d, hLat, hLon, true, f.received, 0);
      d.systemReceived = true; d.systemSeen = f.received;
    }
  } else if (ver == 2) {
    const float hgtM = float(i16(p + 29)) * 0.1f;
    const float altM = float(i16(p + 31)) * 0.1f;
    d.hasRelativeAltitude = (stateInfo & 0x0100u) != 0;
    d.relativeAltitude = hgtM;
    if (d.hasRelativeAltitude) { d.hasHeightField = true; d.heightRef = 0; d.rawHeight = hgtM; }
    d.hasAltitude = (stateInfo & 0x0080u) != 0;
    d.altitude = altM;
    const float vn = float(i16(p + 33)) * 0.01f;
    const float ve = float(i16(p + 35)) * 0.01f;
    const float vu = float(i16(p + 37)) * 0.01f;
    d.hasSpeed = true; d.speed = hypotf(vn, ve);
    d.hasVerticalSpeed = true; d.verticalSpeed = vu;
    float yaw = float(i16(p + 39)) * 0.01f;
    yaw = fmodf(yaw, 360.0f); if (yaw < 0.0f) yaw += 360.0f;
    d.hasHeading = true; d.heading = yaw;
    const uint64_t gpsMs = u64(p + 41);
    if (gpsMs >= 1500000000000ULL && gpsMs < 4102444800000ULL) {
      d.hasDjiTimestamp = true;
      d.djiTimestampMs = gpsMs;
    }
    double aLat = 0, aLon = 0;
    if (djiCoordValid(i32(p + 49), i32(p + 53), aLat, aLon)) {
      d.hasOperatorLocation = true; d.opLat = aLat; d.opLon = aLon;
      groundPosition(d, 1, aLat, aLon, true, f.received, 0);
      d.systemReceived = true; d.systemSeen = f.received;
    }
    double hLat = 0, hLon = 0;
    if (djiCoordValid(i32(p + 61), i32(p + 57), hLat, hLon)) {
      homePosition(d, hLat, hLon, true, f.received, 0);
      d.systemReceived = true; d.systemSeen = f.received;
    }
  }
}
inline void mergeGround(GroundPosition &dst, const GroundPosition &src) {
  if (!src.received) return;
  if (!dst.received || (src.valid && (!dst.valid || int32_t(src.seen - dst.seen) >= 0)) ||
      (!dst.valid && int32_t(src.seen - dst.seen) >= 0)) {
    dst = src;
  }
}
inline bool matchesMac(const Device &d, const uint8_t mac[6]) {
  return memcmp(d.mac, mac, 6) == 0 ||
         (d.hasBleMac && memcmp(d.bleMac, mac, 6) == 0) ||
         (d.hasWifiMac && memcmp(d.wifiMac, mac, 6) == 0);
}
inline void updateEffectiveRssi(Device &d) {
  if ((d.sourceMask & 3u) == 3u) d.rssi = d.wifiRssi >= d.bleRssi ? d.wifiRssi : d.bleRssi;
  else if (d.sourceMask & 2u) d.rssi = d.wifiRssi;
  else if (d.sourceMask & 1u) d.rssi = d.bleRssi;
}
inline void trackSequenceCounter(Device &dst, const Frame &f, uint8_t msgType) {
  if (!f.hasCounter) return;
  dst.hasCounter = true;
  dst.lastCounter = f.counter;
  if (f.source == 0) {
    const uint8_t slot = (f.protocol == 0 && msgType <= 5) ? msgType : 6;
    const uint8_t bit = uint8_t(1u << slot);
    if (dst.bleCounterMask & bit) {
      const uint8_t delta = uint8_t(f.counter - dst.bleTypeCounter[slot]);
      if (delta > 1 && delta <= 32) dst.counterGaps += uint32_t(delta - 1);
    }
    dst.bleTypeCounter[slot] = f.counter;
    dst.bleCounterMask |= bit;
  } else {
    const uint8_t slot = f.protocol <= 2 ? f.protocol : 0;
    const uint8_t bit = uint8_t(1u << slot);
    if (dst.wifiCounterMask & bit) {
      const uint8_t delta = uint8_t(f.counter - dst.wifiProtoCounter[slot]);
      if (delta > 1 && delta <= 32) dst.counterGaps += uint32_t(delta - 1);
    }
    dst.wifiProtoCounter[slot] = f.counter;
    dst.wifiCounterMask |= bit;
  }
}
inline void mergeDevice(Device &dst, const Device &src) {
  if (!dst.firstSeen || (src.firstSeen && int32_t(dst.firstSeen - src.firstSeen) > 0)) dst.firstSeen = src.firstSeen;
  if (src.sourceMask & 1u) {
    if (!(dst.sourceMask & 1u) || int32_t(src.bleLastSeen - dst.bleLastSeen) >= 0) {
      dst.bleLastSeen = src.bleLastSeen;
      dst.bleRssi = src.bleRssi;
      dst.blePhy = src.blePhy;
      if (src.hasBleMac) { memcpy(dst.bleMac, src.bleMac, 6); dst.hasBleMac = true; }
    }
    dst.blePackets += src.blePackets;
  }
  if (src.sourceMask & 2u) {
    if (!(dst.sourceMask & 2u) || int32_t(src.wifiLastSeen - dst.wifiLastSeen) >= 0) {
      dst.wifiLastSeen = src.wifiLastSeen;
      dst.wifiRssi = src.wifiRssi;
      dst.wifiChannel = src.wifiChannel;
      if (src.hasWifiMac) { memcpy(dst.wifiMac, src.wifiMac, 6); dst.hasWifiMac = true; }
    }
    dst.wifiPackets += src.wifiPackets;
  }
  dst.sourceMask |= src.sourceMask;
  dst.protocolMask |= src.protocolMask;
  dst.transportMask |= src.transportMask;
  dst.astmVersionMask |= src.astmVersionMask;
  dst.packets += src.packets;
  dst.counterGaps += src.counterGaps;
  for (uint8_t s = 0; s < 7; ++s) {
    const uint8_t bit = uint8_t(1u << s);
    if ((src.bleCounterMask & bit) && !(dst.bleCounterMask & bit)) {
      dst.bleTypeCounter[s] = src.bleTypeCounter[s];
      dst.bleCounterMask |= bit;
    }
  }
  for (uint8_t s = 0; s < 3; ++s) {
    const uint8_t bit = uint8_t(1u << s);
    if ((src.wifiCounterMask & bit) && !(dst.wifiCounterMask & bit)) {
      dst.wifiProtoCounter[s] = src.wifiProtoCounter[s];
      dst.wifiCounterMask |= bit;
    }
  }
  if (int32_t(src.lastSeen - dst.lastSeen) >= 0) {
    dst.lastSeen = src.lastSeen;
    dst.source = src.source;
    dst.transport = src.transport;
    if (src.channel) dst.channel = src.channel;
    if (src.phy) dst.phy = src.phy;
    if (src.type != 0 || !dst.type) dst.type = src.type;
    if (src.hasCounter) { dst.hasCounter = true; dst.lastCounter = src.lastCounter; }
    if (src.hasOui) { dst.hasOui = true; memcpy(dst.oui, src.oui, 3); }
    if (src.lastRawLen) {
      dst.lastRawLen = src.lastRawLen;
      dst.lastRawTotal = src.lastRawTotal;
      memcpy(dst.lastRaw, src.lastRaw, src.lastRawLen);
    }
  }
  if (src.ssid[0]) memcpy(dst.ssid, src.ssid, sizeof(dst.ssid));
  if (src.hasOui && !dst.hasOui) { dst.hasOui = true; memcpy(dst.oui, src.oui, 3); }
  if (src.djiVersion) {
    dst.djiVersion = src.djiVersion;
    dst.djiStateInfo = src.djiStateInfo;
    if (src.hasDjiTimestamp) { dst.hasDjiTimestamp = true; dst.djiTimestampMs = src.djiTimestampMs; }
  }
  if ((dst.protocolMask & 2u) != 0) dst.protocol = 1;
  else if ((dst.protocolMask & 1u) != 0) dst.protocol = 0;
  else if ((dst.protocolMask & 4u) != 0) dst.protocol = 2;
  updateEffectiveRssi(dst);

  // Identity merge: prefer serial number (idType == 1) in primary slot and preserve secondary Basic ID.
  if (src.uasId[0]) {
    if (!dst.uasId[0]) {
      memcpy(dst.uasId, src.uasId, sizeof(dst.uasId));
      dst.idType = src.idType;
    } else if (src.idType == 1 && dst.idType != 1) {
      memcpy(dst.secondaryId, dst.uasId, sizeof(dst.secondaryId));
      dst.secondaryIdType = dst.idType;
      memcpy(dst.uasId, src.uasId, sizeof(dst.uasId));
      dst.idType = 1;
    } else if (src.idType == 1 && dst.idType == 1 && strlen(src.uasId) > strlen(dst.uasId)) {
      memcpy(dst.uasId, src.uasId, sizeof(dst.uasId));
      dst.idType = 1;
    } else if (src.idType != 1 && strcmp(src.uasId, dst.uasId) != 0) {
      memcpy(dst.secondaryId, src.uasId, sizeof(dst.secondaryId));
      dst.secondaryIdType = src.idType;
    }
  }
  if (src.secondaryId[0] && strcmp(src.secondaryId, dst.uasId) != 0) {
    memcpy(dst.secondaryId, src.secondaryId, sizeof(dst.secondaryId));
    dst.secondaryIdType = src.secondaryIdType;
  }
  if (src.operatorId[0]) memcpy(dst.operatorId, src.operatorId, sizeof(dst.operatorId));
  if (src.operatorIdReceived) { dst.operatorIdReceived = true; dst.operatorIdType = src.operatorIdType; }
  if (src.uaTypeReceived) { dst.uaType = src.uaType; dst.uaTypeReceived = true; }
  if (src.selfIdReceived && src.selfDescription[0]) {
    dst.selfIdReceived = true;
    dst.selfDescriptionType = src.selfDescriptionType;
    memcpy(dst.selfDescription, src.selfDescription, sizeof(dst.selfDescription));
  }
  if (src.authReceived) {
    dst.authReceived = true;
    dst.authPagesMask |= src.authPagesMask;
    if (src.authType) dst.authType = src.authType;
    if (src.authPage0Received) {
      dst.authPage0Received = true;
      dst.authPageCount = src.authPageCount;
      dst.authLength = src.authLength;
      dst.authTimestamp = src.authTimestamp;
      dst.authPreviewLen = src.authPreviewLen;
      memcpy(dst.authPreview, src.authPreview, sizeof(dst.authPreview));
    }
  }
  dst.messageMask |= src.messageMask;
  for (size_t i = 0; i < 6; ++i) dst.messageCounts[i] += src.messageCounts[i];

  if (src.cnPackets) {
    dst.cn = src.cn;
    dst.cnVersion = src.cnVersion;
    dst.cnPackets += src.cnPackets;
    memcpy(dst.gbFlags, src.gbFlags, sizeof(dst.gbFlags));
    if (src.hasGcsAltitude) dst.hasGcsAltitude = true;
  }
  if (src.locationReceived) {
    const bool newer = !dst.locationReceived || int32_t(src.locationSeen - dst.locationSeen) >= 0;
    dst.locationReceived = true;
    if (newer) dst.locationSeen = src.locationSeen;
    if (src.hasLocation && (!dst.hasLocation || newer)) {
      dst.hasLocation = true; dst.lat = src.lat; dst.lon = src.lon;
    }
    if (src.hasAltitude && (!dst.hasAltitude || newer)) { dst.hasAltitude = true; dst.altitude = src.altitude; }
    if (src.hasSpeed && (!dst.hasSpeed || newer)) { dst.hasSpeed = true; dst.speed = src.speed; }
    if (src.hasHeading && (!dst.hasHeading || newer)) { dst.hasHeading = true; dst.heading = src.heading; }
    if (src.hasVerticalSpeed && (!dst.hasVerticalSpeed || newer)) { dst.hasVerticalSpeed = true; dst.verticalSpeed = src.verticalSpeed; }
    if (src.hasRelativeAltitude && (!dst.hasRelativeAltitude || newer)) { dst.hasRelativeAltitude = true; dst.relativeAltitude = src.relativeAltitude; }
    if (src.hasHeightField && (!dst.hasHeightField || newer)) { dst.hasHeightField = true; dst.heightRef = src.heightRef; dst.rawHeight = src.rawHeight; }
    if (src.hasPressureAltitude && (!dst.hasPressureAltitude || newer)) { dst.hasPressureAltitude = true; dst.pressureAltitude = src.pressureAltitude; }
    if (src.accuracyReceived && (!dst.accuracyReceived || newer)) {
      dst.accuracyReceived = true;
      dst.horizAcc = src.horizAcc; dst.vertAcc = src.vertAcc;
      if (src.baroAcc) dst.baroAcc = src.baroAcc;
      dst.speedAcc = src.speedAcc; dst.timeAcc = src.timeAcc;
    }
    if (src.hasLocTimestamp && (!dst.hasLocTimestamp || newer)) { dst.hasLocTimestamp = true; dst.locTimestampS = src.locTimestampS; }
    if (src.flightStatus && (!dst.flightStatus || newer)) dst.flightStatus = src.flightStatus;
  }
  if (src.systemReceived) {
    const bool newer = !dst.systemReceived || int32_t(src.systemSeen - dst.systemSeen) >= 0;
    dst.systemReceived = true;
    if (newer) { dst.systemSeen = src.systemSeen; dst.operatorLocationType = src.operatorLocationType; }
    if (src.hasOperatorLocation && (!dst.hasOperatorLocation || newer)) {
      dst.hasOperatorLocation = true; dst.opLat = src.opLat; dst.opLon = src.opLon;
    }
    if (src.hasOperatorAltitude && (!dst.hasOperatorAltitude || newer)) {
      dst.hasOperatorAltitude = true; dst.operatorAltitude = src.operatorAltitude;
    }
    if ((src.areaCount || src.areaRadius) && (!(dst.areaCount || dst.areaRadius) || newer)) {
      dst.areaCount = src.areaCount; dst.areaRadius = src.areaRadius;
    }
    if (src.hasAreaCeiling && (!dst.hasAreaCeiling || newer)) { dst.hasAreaCeiling = true; dst.areaCeiling = src.areaCeiling; }
    if (src.hasAreaFloor && (!dst.hasAreaFloor || newer)) { dst.hasAreaFloor = true; dst.areaFloor = src.areaFloor; }
    if (src.classificationType && (!dst.classificationType || newer)) {
      dst.classificationType = src.classificationType;
      dst.categoryCode = src.categoryCode;
      dst.classCode = src.classCode;
    } else if (src.classCode && !dst.classCode) dst.classCode = src.classCode;
    if (src.hasSystemTimestamp && (!dst.hasSystemTimestamp || newer)) {
      dst.hasSystemTimestamp = true; dst.systemTimestamp = src.systemTimestamp;
    }
  }
  mergeGround(dst.operatorPosition, src.operatorPosition);
  mergeGround(dst.takeoffPosition, src.takeoffPosition);
  mergeGround(dst.homePosition, src.homePosition);
}
struct Table {
  Device devices[MaxDevices]{};
  size_t count = 0;
  uint32_t packets = 0;
  void clear() { count = 0; packets = 0; }
  void expire(uint32_t now) {
    for (size_t i = 0; i < count;) {
      Device &d = devices[i];
      if ((d.sourceMask & 1u) && uint32_t(now - d.bleLastSeen) >= 60000) {
        d.sourceMask &= ~1u;
        d.transportMask &= ~0x03u;
      }
      if ((d.sourceMask & 2u) && uint32_t(now - d.wifiLastSeen) >= 60000) {
        d.sourceMask &= ~2u;
        d.transportMask &= ~0x1Cu;
      }
      if (uint32_t(now - d.lastSeen) >= 60000 || d.sourceMask == 0) {
        devices[i] = devices[--count];
      } else {
        if ((d.sourceMask & 3u) == 1u) d.source = 0;
        else if ((d.sourceMask & 3u) == 2u) d.source = 1;
        updateEffectiveRssi(d);
        ++i;
      }
    }
  }
  bool accept(const Frame &f) {
    DroneRIDData_t cn{};
    if (f.length > MaxPayload || f.protocol > 2) return false;
    if (f.protocol == 0 && !validPayload(f.payload, f.length)) return false;
    if (f.protocol == 1 && !validCn(f.payload, f.length, cn)) return false;
    if (f.protocol == 2 && !validDjiDroneId(f.payload, f.length)) return false;

    Device incoming{};
    memcpy(incoming.mac, f.mac, 6);
    incoming.source = f.source;
    incoming.protocol = f.protocol;
    incoming.transport = f.transport;
    incoming.channel = f.channel;
    incoming.phy = f.phy;
    incoming.rssi = f.rssi;
    incoming.firstSeen = f.received;
    incoming.lastSeen = f.received;
    incoming.packets = 1;
    incoming.sourceMask = f.source ? 2u : 1u;
    incoming.protocolMask = uint8_t(1u << f.protocol);
    if (f.transport < 8) incoming.transportMask = uint8_t(1u << f.transport);
    incoming.lastRawTotal = f.length;
    incoming.lastRawLen = uint8_t(f.length > sizeof(incoming.lastRaw) ? sizeof(incoming.lastRaw) : f.length);
    if (incoming.lastRawLen) memcpy(incoming.lastRaw, f.payload, incoming.lastRawLen);
    if (f.oui[0] || f.oui[1] || f.oui[2]) { incoming.hasOui = true; memcpy(incoming.oui, f.oui, 3); }
    if (f.ssid[0]) memcpy(incoming.ssid, f.ssid, sizeof(incoming.ssid));
    if (f.source) {
      memcpy(incoming.wifiMac, f.mac, 6); incoming.hasWifiMac = true;
      incoming.wifiLastSeen = f.received; incoming.wifiPackets = 1;
      incoming.wifiRssi = f.rssi; incoming.wifiChannel = f.channel;
    } else {
      memcpy(incoming.bleMac, f.mac, 6); incoming.hasBleMac = true;
      incoming.bleLastSeen = f.received; incoming.blePackets = 1;
      incoming.bleRssi = f.rssi; incoming.blePhy = f.phy;
    }

    if (f.protocol == 1) decodeCn(incoming, f, cn);
    else if (f.protocol == 2) decodeDjiDroneId(incoming, f);
    else if ((f.payload[0] >> 4) == 15) {
      const uint8_t packVer = f.payload[0] & 0x0Fu;
      incoming.astmVersionMask |= uint8_t(1u << (packVer < 3 ? packVer : 3));
      for (uint8_t i = 0; i < f.payload[2]; ++i)
        decode(incoming, f.payload + 3 + size_t(i) * MessageSize, f.received);
      incoming.type = 15;
    } else decode(incoming, f.payload, f.received);

    // Match by unified aircraft identity (UAS ID / SN -> secondary ID -> GB UIN -> MAC).
    size_t index = count;
    if (incoming.uasId[0]) {
      for (size_t i = 0; i < count; ++i) {
        if ((devices[i].uasId[0] && strcmp(devices[i].uasId, incoming.uasId) == 0) ||
            (devices[i].secondaryId[0] && strcmp(devices[i].secondaryId, incoming.uasId) == 0) ||
            (incoming.secondaryId[0] && devices[i].uasId[0] && strcmp(devices[i].uasId, incoming.secondaryId) == 0)) {
          index = i;
          break;
        }
      }
    }
    if (index == count && incoming.cn.uin[0]) {
      for (size_t i = 0; i < count; ++i)
        if (devices[i].cn.uin[0] && strcmp(devices[i].cn.uin, incoming.cn.uin) == 0) { index = i; break; }
    }
    if (index == count) {
      for (size_t i = 0; i < count; ++i) {
        const bool sameOrDualBasicId = !incoming.uasId[0] || !devices[i].uasId[0] ||
          strcmp(devices[i].uasId, incoming.uasId) == 0 ||
          (f.protocol == 0 && (devices[i].protocolMask & 1u) && incoming.idType != devices[i].idType);
        if (matchesMac(devices[i], f.mac) && sameOrDualBasicId) {
          index = i;
          break;
        }
      }
    }

    ++packets; // count received transport packets, not submessages
    if (index == count) {
      if (count < MaxDevices) ++count;
      else {
        index = 0;
        for (size_t i = 1; i < count; ++i)
          if (uint32_t(f.received - devices[i].lastSeen) >
              uint32_t(f.received - devices[index].lastSeen)) index = i;
      }
      trackSequenceCounter(incoming, f, incoming.type);
      devices[index] = incoming;
      return true;
    }

    mergeDevice(devices[index], incoming);
    trackSequenceCounter(devices[index], f, incoming.type);

    // Coalesce any earlier MAC-only or secondary-ID orphan entry now that primary SN is known.
    if (devices[index].uasId[0]) {
      for (size_t i = 0; i < count;) {
        if (i != index &&
            ((!devices[i].uasId[0] && matchesMac(devices[i], f.mac)) ||
             (devices[i].uasId[0] && strcmp(devices[i].uasId, devices[index].uasId) == 0) ||
             (devices[index].secondaryId[0] && devices[i].uasId[0] && strcmp(devices[i].uasId, devices[index].secondaryId) == 0))) {
          mergeDevice(devices[index], devices[i]);
          const size_t last = --count;
          if (i != last) {
            devices[i] = devices[last];
            if (index == last) index = i;
          }
          continue;
        }
        ++i;
      }
    }
    return true;
  }
};
// Inputs exclude the four-byte 802.11 FCS. Returns matching complete ASTM IE.
inline bool wifiPayload(const uint8_t *frame, size_t n, const uint8_t *&out, size_t &length) {
  if (!frame || n < 36 || ((frame[0] & 0xFC) != 0x80 && (frame[0] & 0xFC) != 0x50)) return false;
  for (size_t pos = 36; pos + 2 <= n;) {
    size_t len = frame[pos + 1];
    if (pos + 2 + len > n) return false;
    const uint8_t *ie = frame + pos + 2;
    if (frame[pos] == 221 && len >= 6 && ie[0] == 0xFA && ie[1] == 0x0B &&
        ie[2] == 0xBC && ie[3] == 0x0D) {
      out = ie + 5; length = len - 5; // OUI, type, counter
      return length <= MaxPayload && validPayload(out, length);
    }
    pos += 2 + len;
  }
  return false;
}
} // namespace rid
