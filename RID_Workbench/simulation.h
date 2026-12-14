#pragma once
#include "tx_codec.h"
#include "model_codes.h"
#include <stdio.h>

namespace lab {
constexpr uint16_t SimCount = 200;
constexpr uint32_t SimMinRadiusM = 100, SimMaxRadiusM = 50000;
constexpr double SimRadius = 10000.0, SimPi = 3.14159265358979323846, SimEarth = 6378137.0;
constexpr double SimMaxPilotRange = 10000.0; // Every aircraft stays within +-10 km of its controller.
// Single slot per active drone per cycle (operator / takeoff alternate across cycles):
// 200 drones -> ~1.6 s Wi-Fi cycle, ~5.0 s BLE 5 cycle; 100 drones -> ~0.8 s Wi-Fi, ~2.5 s BLE 5.
constexpr uint32_t SimWifiSlotMs = 8, SimBleSlotMs = 25;
// Mainland China active models with verified 20-char factory SN prefixes recognized across domestic detectors.
constexpr const char *SimModels[] = {"mini5pro","mavic4pro","air3s","flip","neo",
  "mini4pro","mini4k","mini3","air3","air2s",
  "mavicair2","avata2","mavic3pro","mavic3classic","mavic3",
  "inspire3","matrice4t","matrice30t","mavic3e","antigravitya1"};
constexpr uint8_t SimModelCount = sizeof(SimModels)/sizeof(SimModels[0]);
inline bool knownSimModel(const char *s) { for(auto name:SimModels)if(!strcmp(name,s))return true;return false; }
inline const char *simModelPrefix(const char *model) {
  if(!strcmp(model,"mavicair2"))return "1581F3N3";
  for(const auto &entry:rid::SerialModels)
    if(entry.model[0] && !strcmp(entry.model,model))return entry.prefix;
  return nullptr;
}
inline bool validSimCount(uint16_t n) { return n==1 || n==10 || n==20 || n==50 || n==100 || n==200; }
inline bool validSimRadius(uint32_t r) {
  return r >= SimMinRadiusM && r <= SimMaxRadiusM;
}
enum class SimPhase : uint8_t {
  Ground = 0, Takeoff = 1, Cruise = 2, Hover = 3, Return = 4, Landing = 5, Landed = 6, Off = 7
};
inline const char *simPhaseName(SimPhase p) {
  switch (p) {
    case SimPhase::Ground:  return "ground";
    case SimPhase::Takeoff: return "takeoff";
    case SimPhase::Cruise:  return "cruise";
    case SimPhase::Hover:   return "hover";
    case SimPhase::Return:  return "return";
    case SimPhase::Landing: return "landing";
    case SimPhase::Landed:  return "landed";
    case SimPhase::Off:     return "off";
  }
  return "ground";
}
struct SimConfig {
  uint32_t seed = 1;
  uint16_t duration = 60, count = 200;
  uint32_t radiusM = 10000;
  double centerLat = 31.2300, centerLon = 121.4700;
  int8_t model = -1; // -1 = balanced, seed-shuffled model labels
  bool wifi = true, ble = true;
  TxStandard standard = TxStandard::Astm;
};
inline bool valid(const SimConfig &c) {
  return c.seed && c.duration >= 30 && c.duration <= 600 && (c.wifi || c.ble) &&
    validSimCount(c.count) && validSimRadius(c.radiusM) &&
    isfinite(c.centerLat) && isfinite(c.centerLon) &&
    fabs(c.centerLat)<=85 && fabs(c.centerLon)<=180 && c.model>=-1 && c.model<SimModelCount;
}
// Staggered online (arming / motor-spinup) schedule in index order.
// Radio schedulers skip drones before simOnlineMs and after SimPhase::Off.
inline uint32_t simOnlineSpanMs(const SimConfig &c) {
  if (c.count <= 1) return 0;
  const double target = c.count <= 20 ? double(c.count) * 180.0 : (c.count <= 100 ? 10000.0 : 10800.0);
  return uint32_t(fmin(target, double(c.duration) * 180.0));
}
inline uint32_t simOnlineMs(const SimConfig &c, uint16_t index) {
  if (c.count <= 1 || index == 0) return 0;
  return uint32_t((uint64_t(index) * simOnlineSpanMs(c)) / c.count);
}
inline uint16_t simActiveCount(const SimConfig &c, uint32_t elapsed) {
  if (c.count <= 1) return 1;
  const uint32_t span = simOnlineSpanMs(c);
  if (!span || elapsed >= span) return c.count;
  uint16_t active = uint16_t((uint64_t(elapsed) * c.count) / span) + 1;
  return active > c.count ? c.count : active;
}
inline uint32_t simSlotMs(const SimConfig &c, bool ble, uint16_t activeCount = 0) {
  const uint16_t n = activeCount ? activeCount : c.count;
  const uint32_t minimum = ble ? SimBleSlotMs : SimWifiSlotMs;
  const uint32_t target = 1000 / (n < 4 ? 4 : n);
  return target > minimum ? target : minimum;
}
inline uint32_t simJitteredSlotMs(const SimConfig &c, bool ble, uint16_t activeCount, uint32_t entropy) {
  const uint32_t base = simSlotMs(c, ble, activeCount);
  // Hardware-like micro-jitter (Wi-Fi: -2..+4 ms, BLE: -4..+7 ms) breaks metronomic cadence.
  const int32_t delta = ble ? (int32_t(entropy % 12u) - 4) : (int32_t(entropy % 7u) - 2);
  const int32_t minFloor = ble ? 22 : 6;
  const int32_t out = int32_t(base) + delta;
  return uint32_t(out < minFloor ? minFloor : out);
}
struct SimDevice {
  Config flight;
  char model[21]{};
  char beaconSsid[20]{};
  double takeoffLat = 0, takeoffLon = 0;
  float takeoffAltitude = 0;
  float pressureAltitude = INV_ALT;
  TelemetryAccuracy accuracy{};
  float speed = 0, verticalSpeed = 0, heading = 0;
  float opTakeoffDistM = 0;
  uint32_t onlineMs = 0;
  SimPhase phase = SimPhase::Ground;
  bool broadcasting = false;
  uint8_t wifiMac[6]{}, bleMac[6]{};
};
struct SimRng {
  uint32_t s;
  explicit SimRng(uint32_t seed, uint32_t salt = 0)
    : s((seed ^ 0x9E3779B9u) + salt * 0x85EBCA6Bu + 0x27D4EB2Du) { next(); }
  uint32_t next() {
    uint32_t z = (s += 0x9E3779B9u);
    z = (z ^ (z >> 16)) * 0x85EBCA6Bu;
    z = (z ^ (z >> 13)) * 0xC2B2AE35u;
    return z ^ (z >> 16);
  }
  double unit() { return double(next() & 0xFFFFFFu) / 16777216.0; }
  double range(double lo, double hi) { return lo + (hi - lo) * unit(); }
};
inline double simClamp(double v, double lo, double hi) { return v < lo ? lo : v > hi ? hi : v; }
inline double simNormDeg(double deg) {
  double a = fmod(deg, 360.0);
  return a < 0 ? a + 360.0 : a;
}
inline void simFillAlnum(SimRng &rng, char *out, size_t count) {
  // Base-32-like human-readable uppercase alphabet (omits I/O to resemble real serials/CAA IDs).
  static constexpr char kAlpha[] = "0123456789ABCDEFGHJKLMNPQRSTUVWXYZ";
  constexpr uint32_t kLen = sizeof(kAlpha) - 1;
  for (size_t i = 0; i < count; ++i) out[i] = kAlpha[rng.next() % kLen];
  out[count] = '\0';
}
// C2-smooth raised-cosine acceleration/deceleration trapezoidal profile:
// returns position fraction p in [0, 1] and analytical dp/dt = vel in [0, 1/(T-ta)].
inline void simTrapezoid(double dt, double T, double maxRamp, double &p, double &dpdt) {
  if (T <= 1e-6 || dt <= 0) { p = 0; dpdt = 0; return; }
  if (dt >= T) { p = 1; dpdt = 0; return; }
  const double ta = fmin(maxRamp, T * 0.35);
  const double vn = 1.0 / (T - ta);
  if (dt < ta) {
    const double u = SimPi * dt / ta;
    p = 0.5 * vn * (dt - (ta / SimPi) * sin(u));
    dpdt = 0.5 * vn * (1.0 - cos(u));
  } else if (dt <= T - ta) {
    p = 0.5 * vn * ta + vn * (dt - ta);
    dpdt = vn;
  } else {
    const double tau = dt - (T - ta), u = SimPi * tau / ta;
    p = 1.0 - 0.5 * vn * ta + 0.5 * vn * (tau + (ta / SimPi) * sin(u));
    dpdt = 0.5 * vn * (1.0 + cos(u));
  }
}
// Smooth climb continuation: starts at h0 with vertical velocity v0,
// holds steady v0 then raised-cosine decelerates to vz=0 at targetH.
inline void simClimbContinuation(double dt, double h0, double targetH, double v0,
                                 double &outT, double &outH, double &outVz) {
  const double dh = targetH - h0;
  if (dh <= 1e-3 || v0 <= 1e-3) { outT = 0; outH = targetH; outVz = 0; return; }
  double td = fmin(3.0, 2.0 * dh / v0);
  double hDecel = 0.5 * v0 * td;
  double tc = (dh > hDecel) ? (dh - hDecel) / v0 : 0.0;
  outT = tc + td;
  if (dt <= 0) { outH = h0; outVz = v0; return; }
  if (dt >= outT) { outH = targetH; outVz = 0; return; }
  if (dt <= tc) {
    outH = h0 + v0 * dt;
    outVz = v0;
  } else {
    const double tau = dt - tc, u = SimPi * tau / td;
    outH = h0 + v0 * tc + 0.5 * v0 * (tau + (td / SimPi) * sin(u));
    outVz = 0.5 * v0 * (1.0 + cos(u));
  }
}
// Spherical exponential map: offsets are distances from the selected WGS-84
// coordinate, with no longitude discontinuity in the motion or its derivative.
inline void simProject(double lat,double lon,double x,double y,double vx,double vy,
                       double &outLat,double &outLon,double &outVe,double &outVn) {
  double p=lat*SimPi/180,l=lon*SimPi/180,r=hypot(x,y);
  double c[3]={cos(p)*cos(l),cos(p)*sin(l),sin(p)};
  double e[3]={-sin(l),cos(l),0},n[3]={-sin(p)*cos(l),-sin(p)*sin(l),cos(p)};
  double pos[3],vel[3];
  for(int k=0;k<3;++k){
    if(r<1e-8){pos[k]=c[k];vel[k]=vx*e[k]+vy*n[k];continue;}
    double u=(x*e[k]+y*n[k])/r,rdot=(x*vx+y*vy)/r;
    double udot=(vx*e[k]+vy*n[k]-u*rdot)/r;
    pos[k]=cos(r/SimEarth)*c[k]+sin(r/SimEarth)*u;
    vel[k]=-sin(r/SimEarth)*rdot*c[k]+cos(r/SimEarth)*rdot*u+SimEarth*sin(r/SimEarth)*udot;
  }
  p=atan2(pos[2],hypot(pos[0],pos[1]));l=atan2(pos[1],pos[0]);
  outLat=p*180/SimPi;outLon=l*180/SimPi;
  outVe=-vel[0]*sin(l)+vel[1]*cos(l);
  outVn=-vel[0]*sin(p)*cos(l)-vel[1]*sin(p)*sin(l)+vel[2]*cos(p);
}
struct SimProfile {
  double cruiseMin, cruiseMax, orbitMin, orbitMax, climbMin, climbMax, descMin, descMax, altMin, altMax;
  double rampSec, orbitRadiusScale, hoverDriftMin, hoverDriftMax, hoverVertAmp;
  bool rtkCapable;
};
inline SimProfile simModelProfile(const char *model) {
  // 7 distinct airframe dynamics classes (palm ultralight, sub-250g mini, FPV cinewhoop,
  // mid-size aerial, flagship cinema, heavy cinema Inspire 3, and enterprise RTK Matrice/M3E).
  if (!strncmp(model, "neo", 3) || !strncmp(model, "flip", 4))
    return {3.5, 6.8, 2.2, 4.2, 1.5, 2.6, 1.4, 2.2, 16.0, 58.0, 2.1, 0.58, 0.65, 1.30, 0.32, false};
  if (!strncmp(model, "avata", 5))
    return {8.5, 15.5, 5.0, 8.8, 3.5, 5.8, 2.8, 4.4, 18.0, 78.0, 1.4, 0.78, 0.45, 0.95, 0.28, false};
  if (!strncmp(model, "mini", 4))
    return {4.8, 9.2, 2.6, 5.2, 2.2, 3.5, 1.8, 2.8, 26.0, 95.0, 2.4, 0.85, 0.35, 0.80, 0.24, false};
  if (!strncmp(model, "inspire", 7))
    return {9.0, 16.5, 4.2, 8.0, 4.0, 6.4, 2.8, 4.5, 45.0, 120.0, 3.4, 1.32, 0.08, 0.22, 0.10, true};
  if (!strncmp(model, "matrice", 7) || !strcmp(model, "mavic3e"))
    return {6.5, 12.5, 3.0, 5.8, 3.4, 5.6, 2.5, 4.0, 45.0, 120.0, 3.0, 1.10, 0.08, 0.20, 0.10, true};
  if (!strncmp(model, "mavic3", 6) || !strncmp(model, "mavic4", 6))
    return {6.8, 13.2, 3.4, 6.8, 3.2, 5.4, 2.4, 3.8, 40.0, 120.0, 2.8, 1.15, 0.18, 0.45, 0.16, false};
  return {6.2, 12.0, 3.2, 6.4, 2.8, 4.6, 2.2, 3.5, 34.0, 114.0, 2.6, 1.00, 0.25, 0.65, 0.22, false};
}
// C1-smooth raised-cosine Tukey envelope for hover GPS drift & IMU micro-corrections:
// equals 0 with derivative 0 at dt=0 and dt=T, so entry/exit velocity stays strictly continuous.
inline void simHoverDrift(double dt, double T, double ampH, double ampZ, uint32_t salt,
                          double &de, double &dn, double &dh, double &ve, double &vn, double &vz) {
  if (T <= 0.4 || dt <= 0.0 || dt >= T || (ampH <= 0.0 && ampZ <= 0.0)) {
    de = dn = dh = ve = vn = vz = 0.0;
    return;
  }
  const double tr = fmin(1.6, T * 0.45);
  double w = 1.0, dw = 0.0;
  if (dt < tr) {
    const double u = SimPi * dt / tr;
    w = 0.5 * (1.0 - cos(u));
    dw = 0.5 * (SimPi / tr) * sin(u);
  } else if (dt > T - tr) {
    const double tau = T - dt, u = SimPi * tau / tr;
    w = 0.5 * (1.0 - cos(u));
    dw = -0.5 * (SimPi / tr) * sin(u);
  }
  SimRng hr(salt, 0x484F5652u);
  const double s1 = (hr.next() & 1u) ? 1.0 : -1.0;
  const double s2 = (hr.next() & 1u) ? 1.0 : -1.0;
  const double s3 = (hr.next() & 1u) ? 1.0 : -1.0;
  const double w1 = 0.31, w2 = 0.67, w3 = 0.47, wh = 0.41;
  const double fe = ampH * (0.68 * s1 * sin(w1 * dt) + 0.16 * s2 * (1.0 - cos(w2 * dt)));
  const double dfe = ampH * (0.68 * s1 * w1 * cos(w1 * dt) + 0.16 * s2 * w2 * sin(w2 * dt));
  const double fn = ampH * (0.34 * s2 * (1.0 - cos(w1 * dt)) + 0.32 * s3 * sin(w3 * dt));
  const double dfn = ampH * (0.34 * s2 * w1 * sin(w1 * dt) + 0.32 * s3 * w3 * cos(w3 * dt));
  const double fz = ampZ * s3 * sin(wh * dt);
  const double dfz = ampZ * s3 * wh * cos(wh * dt);
  de = w * fe; ve = dw * fe + w * dfe;
  dn = w * fn; vn = dw * fn + w * dfn;
  dh = w * fz; vz = dw * fz + w * dfz;
}
// Dynamic GPS/Baro accuracy random walk reflecting altitude, multipath near buildings,
// airframe GNSS/RTK class, and slow satellite geometry drift (never frozen at static constants).
inline TelemetryAccuracy simDynamicAccuracy(uint32_t seed, uint16_t index, double tSec,
                                            double heightM, double distToBldgM, bool rtkCapable) {
  SimRng ar(seed ^ 0xACCE5501u, uint32_t(index) * 31u + 7u);
  const double p1 = ar.range(0.0, 2.0 * SimPi), p2 = ar.range(0.0, 2.0 * SimPi), p3 = ar.range(0.0, 2.0 * SimPi);
  const double baseBias = ar.range(-0.14, 0.14);
  double q = 0.50 + baseBias;
  if (heightM < 12.0) q -= 0.24 * (1.0 - heightM / 12.0); // low-altitude ground/urban multipath
  else if (heightM >= 25.0) q += 0.14;                    // clear sky view
  if (distToBldgM < 45.0) q -= 0.16 * (1.0 - distToBldgM / 45.0); // building reflection near POI
  if (rtkCapable) q += 0.30;
  // Smooth multi-scale random walk over 12–40 s correlation windows
  q += 0.20 * sin(tSec * 0.21 + p1) + 0.13 * cos(tSec * 0.085 + p2) + 0.07 * sin(tSec * 0.43 + p3);
  q = simClamp(q, 0.0, 1.0);
  TelemetryAccuracy a{};
  if (q < 0.28) a.horiz = ODID_HOR_ACC_30_METER;
  else if (q < 0.62) a.horiz = ODID_HOR_ACC_10_METER;
  else if (q < 0.86 || !rtkCapable) a.horiz = ODID_HOR_ACC_3_METER;
  else a.horiz = ODID_HOR_ACC_1_METER;

  if (q < 0.30) a.vert = ODID_VER_ACC_10_METER;
  else if (q < 0.82 || !rtkCapable) a.vert = ODID_VER_ACC_3_METER;
  else a.vert = ODID_VER_ACC_1_METER;

  a.baro = (q >= 0.48) ? ODID_VER_ACC_3_METER : ODID_VER_ACC_10_METER;
  if (q < 0.25) a.speed = ODID_SPEED_ACC_3_METERS_PER_SECOND;
  else if (q < 0.76) a.speed = ODID_SPEED_ACC_1_METERS_PER_SECOND;
  else a.speed = ODID_SPEED_ACC_0_3_METERS_PER_SECOND;

  if (q < 0.25) a.time = ODID_TIME_ACC_0_3_SECOND;
  else if (q < 0.58) a.time = ODID_TIME_ACC_0_2_SECOND;
  else a.time = ODID_TIME_ACC_0_1_SECOND;
  return a;
}
// Manufacturer-consistent unicast Wi-Fi MAC OUI (real IEEE DJI OUIs for DJI models,
// distinct non-sequential LAA MAC for non-DJI models) + non-sequential BLE static random MAC.
inline void simFillMacs(uint32_t seed, uint16_t index, const char *model, uint8_t wifiMac[6], uint8_t bleMac[6]) {
  static constexpr uint8_t kDjiOuis[][3] = {
    {0x60, 0x60, 0x1F}, {0x34, 0xD2, 0x62}, {0x48, 0x1C, 0xB9},
    {0x04, 0xA8, 0x5A}, {0xE4, 0x7A, 0x2C}, {0x58, 0xB8, 0x58}, {0xD0, 0xB3, 0x3F}
  };
  SimRng mr(seed ^ 0x4D414331u, uint32_t(index) + 19u);
  const bool isDji = strncmp(model, "antigravity", 11) != 0;
  // Bijective 24-bit lower suffix guarantees 0 collisions across 200 drones without sequential tails.
  const uint32_t wLow = ((uint32_t(index) * 0x9E3779B1u) ^ (seed * 0x85EBCA6Bu + 0x13579Bu)) & 0xFFFFFFu;
  if (isDji) {
    const uint8_t *oui = kDjiOuis[mr.next() % (sizeof(kDjiOuis) / sizeof(kDjiOuis[0]))];
    wifiMac[0] = oui[0]; wifiMac[1] = oui[1]; wifiMac[2] = oui[2];
  } else {
    wifiMac[0] = uint8_t((mr.next() & 0xFCu) | 0x02u); // non-DJI locally administered unicast
    wifiMac[1] = uint8_t(mr.next() & 0xFFu);
    wifiMac[2] = uint8_t(mr.next() & 0xFFu);
  }
  wifiMac[3] = uint8_t((wLow >> 16) & 0xFFu);
  wifiMac[4] = uint8_t((wLow >> 8) & 0xFFu);
  wifiMac[5] = uint8_t(wLow & 0xFFu);

  const uint32_t bLow = ((uint32_t(index) * 0x85EBCA6Bu) ^ (seed * 0xC2B2AE35u + 0x2468ACu)) & 0xFFFFFFu;
  bleMac[0] = uint8_t((mr.next() & 0x3Fu) | 0xC0u); // BLE static random address (top 2 bits = 11)
  bleMac[1] = uint8_t(mr.next() & 0xFFu);
  bleMac[2] = uint8_t(mr.next() & 0xFFu);
  bleMac[3] = uint8_t((bLow >> 16) & 0xFFu);
  bleMac[4] = uint8_t((bLow >> 8) & 0xFFu);
  bleMac[5] = uint8_t(bLow & 0xFFu);
}
inline bool simulatedDevice(const SimConfig &cfg, uint16_t index, uint32_t elapsed, SimDevice &d) {
  if (!valid(cfg) || index >= cfg.count) return false;
  const uint32_t seed = cfg.seed;
  d = SimDevice{};
  d.onlineMs = simOnlineMs(cfg, index);

  // Realistic non-sequential Operator/Controller ID (16-char CAA/UOM-style alphanumeric, no hyphens or 001..100).
  SimRng idRng(seed ^ 0x51A7BEEFu, uint32_t(index) * 2654435761u + 17u);
  static constexpr const char *kOpPrefixes[] = {"CHN", "UAS"};
  const char *opPfx = kOpPrefixes[idRng.next() & 1u];
  char opTail[14];
  simFillAlnum(idRng, opTail, 13);
  snprintf(d.flight.operatorId, sizeof(d.flight.operatorId), "%s%s", opPfx, opTail);

  // Coprime permutation across SimModelCount (gcd(37, 20) == 1): balanced representation in 20/50/100/200 fleets.
  const unsigned model = cfg.model < 0 ? unsigned((uint32_t(index) * 37u + seed % SimModelCount) % SimModelCount) : unsigned(cfg.model);
  snprintf(d.model, sizeof(d.model), "%s", SimModels[model]);
  char snTail[13];
  simFillAlnum(idRng, snTail, 12);
  if (const char *prefix = simModelPrefix(d.model))
    snprintf(d.flight.uasId, sizeof(d.flight.uasId), "%s%s", prefix, snTail);
  else
    snprintf(d.flight.uasId, sizeof(d.flight.uasId), "1581F9DE%s", snTail);

  // Natural pilot distribution inside configurable radiusM (100 m .. 50 km):
  // 7 scenic hotspots (~65%) + organic scatter (~35%), scaled cleanly to cfg.radiusM.
  const double areaR = double(cfg.radiusM);
  const double pilotMaxR = fmax(12.0, fmin(areaR * 0.88, areaR - 22.0));
  SimRng globalRng(seed, 0xA11CEu);
  const double regionalQnhM = globalRng.range(-16.0, 18.0); // shared local pressure/geoid offset
  constexpr int ClusterCount = 7;
  double clusterE[ClusterCount]{}, clusterN[ClusterCount]{}, clusterSpread[ClusterCount]{};
  for (int k = 0; k < ClusterCount; ++k) {
    const double cr = globalRng.range(areaR * 0.08, areaR * 0.72);
    const double ca = globalRng.range(0.0, 2.0 * SimPi);
    clusterE[k] = cr * cos(ca);
    clusterN[k] = cr * sin(ca);
    clusterSpread[k] = globalRng.range(areaR * 0.05, areaR * 0.18);
  }

  SimRng rng(seed, uint32_t(index) + 1u);
  double opE = 0.0, opN = 0.0;
  if (cfg.count > 1) {
    if (rng.unit() < 0.65) {
      const int cid = int(rng.next() % ClusterCount);
      const double spread = clusterSpread[cid] * (rng.unit() + rng.unit()) * 0.5;
      const double a = rng.range(0.0, 2.0 * SimPi);
      opE = clusterE[cid] + spread * cos(a);
      opN = clusterN[cid] + spread * sin(a);
    } else {
      const double r = pilotMaxR * sqrt(rng.unit());
      const double a = rng.range(0.0, 2.0 * SimPi);
      opE = r * cos(a);
      opN = r * sin(a);
    }
    const double rOp = hypot(opE, opN);
    if (rOp > pilotMaxR) { opE *= pilotMaxR / rOp; opN *= pilotMaxR / rOp; }
  }

  // Takeoff point sits near operator/controller GPS within 1.2..4.8 m at arming, never overlapping.
  const double opDist = rng.range(1.2, 4.8);
  const double opAngle = rng.range(0.0, 2.0 * SimPi);
  const double toE = opE + opDist * sin(opAngle);
  const double toN = opN + opDist * cos(opAngle);

  // Pilot live walking/repositioning path during flight (~75% stroll 5..30 m to frame shot,
  // then drift back near landing spot; ~25% stay seated within +-1.8 m).
  const bool pilotWalks = rng.unit() < 0.75;
  const double walkRange = pilotWalks ? fmin(rng.range(5.0, 28.0), fmax(2.0, areaR * 0.15)) : rng.range(0.4, 1.8);
  const double walkDir = rng.range(0.0, 2.0 * SimPi);
  const double walkW = rng.range(0.045, 0.11);
  const double walkPhase = rng.range(0.0, 2.0 * SimPi);

  // Landing spot sits within +-20 m of takeoff point (2.0..18.5 m random offset, natural manual/RTH landing).
  const double landDist = rng.range(2.0, 18.5);
  const double landAngle = rng.range(0.0, 2.0 * SimPi);
  double landE = toE + landDist * sin(landAngle);
  double landN = toN + landDist * cos(landAngle);
  const double rLandArea = hypot(landE, landN);
  if (rLandArea > areaR - 5.0 && rLandArea > 1e-3) {
    // Keep landing inside areaR while still within 20 m of takeoff
    landE = toE - landDist * sin(landAngle);
    landN = toN - landDist * cos(landAngle);
  }

  const SimProfile prof = simModelProfile(d.model);
  d.takeoffAltitude = 10.0f + float(int(rng.range(0.0, 36.0))) * 0.5f;
  const double baroBiasM = rng.range(-1.8, 1.8);
  const double baroPhase = rng.range(0.0, 2.0 * SimPi);
  const double hoverAmpH = rng.range(prof.hoverDriftMin, prof.hoverDriftMax);
  const double hoverAmpZ = prof.hoverVertAmp * rng.range(0.7, 1.15);
  d.flight.opAltitude = d.takeoffAltitude + 1.5f;

  // Human aerial-photography flight around a target building/landmark:
  // 1) Arm & constant-acceleration liftoff (tLift: 1.5..2.3 s, 0 -> ~3-4 m)
  // 2) Diagonal climb-out to the orbit entry point around a target building (simultaneous climb + fly out)
  // 3) Framing hover with realistic C1 GPS/IMU micro-drift pointing at the building
  // 4) Smooth cinematic POI orbit around the building (110..260 deg arc, optional gentle altitude sweep)
  // 5) Mid-shoot hover pause with subtle drift
  // 6) Optional extra cinematic pass (pull-back / fly-by + hover, or second orbit arc on longer runs)
  // 7) Return smoothly to landing spot (within +-20 m of takeoff) -> brief hover -> vertical landing ->
  //    3..5 s ground disarm (ODID_STATUS_GROUND) -> Power Off (SimPhase::Off, stops broadcasting!).
  const double dur = double(cfg.duration);
  const double climbRate = rng.range(prof.climbMin, prof.climbMax);
  const double descRate = rng.range(prof.descMin, prof.descMax);
  const double cruiseSpeed = rng.range(prof.cruiseMin, prof.cruiseMax);
  const double orbitSpeed = rng.range(prof.orbitMin, prof.orbitMax);

  const double altCap = dur <= 40.0 ? fmin(prof.altMax, 48.0) : prof.altMax;
  const double altFloor = fmin(prof.altMin, altCap - 6.0);
  const double cruiseH = rng.range(altFloor, altCap);
  const double tLift = rng.range(1.5, 2.2);
  const double accelZ = climbRate / tLift;
  const double hLift = 0.5 * accelZ * tLift * tLift;
  double tClimbCont = 0.0, tmpH = 0.0, tmpVz = 0.0;
  simClimbContinuation(0.0, hLift, cruiseH, climbRate, tClimbCont, tmpH, tmpVz);

  // Budget mission distances cleanly to availFlight so every drone flies at realistic speed
  // (never compressed/overspeed) and completes orbit -> return -> landing (+-20 m) -> disarm -> power-off!
  const double onlineSec = double(d.onlineMs) / 1000.0;
  const double availFlight = fmax(22.0, dur - onlineSec);
  const double targetEndFlight = (cfg.count == 1)
    ? (availFlight * 0.88)
    : (availFlight * rng.range(0.76, 0.96));
  const double tLandHold = 1.8;
  const double tDisarmGround = rng.range(3.0, 4.8);
  const double landEst = simClamp(fmax(cruiseH, 28.0) / descRate, 5.5, 24.0);
  const double airBudget = fmax(12.0, targetEndFlight - tLift - tLandHold - landEst - tDisarmGround);

  // Pick a realistic target building position within +-10 km of controller, inside areaR, and reachable in airBudget.
  const double maxShootRange = fmin(SimMaxPilotRange * 0.90, fmin(areaR * 0.50, airBudget * cruiseSpeed * 0.17));
  const double minDesired = fmin(95.0, fmax(24.0, areaR * 0.25));
  const double bldgDistMin = fmin(fmax(minDesired, fmin(areaR * 0.32, tClimbCont * 3.8 + 20.0)), fmax(22.0, maxShootRange * 0.72));
  const double bldgDistMax = fmax(bldgDistMin + fmin(18.0, areaR * 0.10), fmin(1600.0, maxShootRange));
  const double bldgDist = rng.range(bldgDistMin, bldgDistMax);
  // Point generally inward if pilot is near the outer boundary of areaR so the whole shoot stays inside areaR.
  double bldgAz = rng.range(0.0, 2.0 * SimPi);
  if (hypot(opE, opN) > areaR * 0.50) {
    bldgAz = atan2(-opE, -opN) + rng.range(-1.05, 1.05);
  }
  double bldgE = toE + bldgDist * sin(bldgAz);
  double bldgN = toN + bldgDist * cos(bldgAz);

  // Orbit geometry around the target building: scales per airframe class and custom radius (100 m..50 km).
  const double maxOrbitR = fmin(85.0 * prof.orbitRadiusScale, fmin(areaR * 0.14, bldgDist * 0.38));
  const double minOrbitR = fmin(24.0 * prof.orbitRadiusScale, fmax(8.0, maxOrbitR * 0.55));
  const double orbitR = rng.range(minOrbitR, fmax(minOrbitR + 2.5, maxOrbitR));
  const double safeArea = fmax(10.0, areaR - orbitR - 4.0);
  const double rBldgArea = hypot(bldgE, bldgN);
  if (rBldgArea > safeArea && rBldgArea > 1e-3) {
    bldgE *= safeArea / rBldgArea;
    bldgN *= safeArea / rBldgArea;
  }
  const double rBldgOp = hypot(bldgE - opE, bldgN - opN);
  const double safeOp = SimMaxPilotRange - orbitR - 120.0;
  if (rBldgOp > safeOp && rBldgOp > 1e-3) {
    bldgE = opE + (bldgE - opE) * (safeOp / rBldgOp);
    bldgN = opN + (bldgN - opN) * (safeOp / rBldgOp);
  }

  // Orbit entry point sits on the side of the building facing the takeoff pad.
  const double entryAngle = atan2(toN - bldgN, toE - bldgE);
  const double entryE = bldgE + orbitR * cos(entryAngle);
  const double entryN = bldgN + orbitR * sin(entryAngle);
  const double orbitSign = (rng.unit() < 0.5) ? 1.0 : -1.0;
  const double maxArcByTime = simClamp((airBudget * 0.22 * orbitSpeed) / fmax(15.0, orbitR), 1.4, 4.2);
  const double minArc = fmin(1.85, maxArcByTime * 0.7);
  const double orbitArc = orbitSign * rng.range(minArc, fmax(minArc + 0.15, maxArcByTime));
  const double orbitEndAngle = entryAngle + orbitArc;
  const double orbitEndE = bldgE + orbitR * cos(orbitEndAngle);
  const double orbitEndN = bldgN + orbitR * sin(orbitEndAngle);
  const double orbitEndH = simClamp(cruiseH + rng.range(-10.0, 14.0), 15.0, altCap);

  const double outDist = hypot(entryE - toE, entryN - toN);
  const double tOut = simClamp(outDist / cruiseSpeed + prof.rampSec, fmax(5.5, tClimbCont + 0.8), 60.0);
  const double tFrameHover = rng.range(dur <= 40.0 ? 1.5 : 2.5, dur <= 40.0 ? 2.5 : 5.0);
  const double orbitLen = fabs(orbitArc) * orbitR;
  const double tOrbit = simClamp(orbitLen / orbitSpeed + prof.rampSec, 6.0, 58.0);
  const double tMidHover = rng.range(dur <= 40.0 ? 1.5 : 3.5, dur <= 40.0 ? 3.0 : 9.0);

  // Build up to 12 additional cinematic shots (linear pull-back/fly-by passes or counter-orbits) for long runs (60-600 s).
  const double initDir = outDist > 1e-3 ? simNormDeg(atan2(entryE - toE, entryN - toN) * 180.0 / SimPi) : simNormDeg(bldgAz * 180.0 / SimPi);

  double curE = toE, curN = toN, curH = 0.0;
  double curVe = 0.0, curVn = 0.0, curVz = 0.0;
  double curHeading = initDir;
  SimPhase phase = SimPhase::Ground;

  if (elapsed == 0 || elapsed <= d.onlineMs) {
    phase = SimPhase::Ground;
    curE = toE; curN = toN; curH = 0.0;
    curHeading = initDir;
  } else {
    const double tFlight = double(elapsed - d.onlineMs) / 1000.0;
    if (tFlight <= tLift) {
      // Immediate constant-acceleration liftoff right after arming.
      phase = SimPhase::Takeoff;
      curE = toE; curN = toN;
      curH = 0.5 * accelZ * tFlight * tFlight;
      curVz = accelZ * tFlight;
      curHeading = initDir;
    } else if (tFlight <= tLift + tOut) {
      // Simultaneous climb-out + fly outward toward building orbit entry!
      const double dt = tFlight - tLift;
      double p, dpdt;
      simTrapezoid(dt, tOut, prof.rampSec, p, dpdt);
      const double de = entryE - toE, dn = entryN - toN;
      curE = toE + de * p;
      curN = toN + dn * p;
      curVe = de * dpdt;
      curVn = dn * dpdt;
      double dummyT;
      simClimbContinuation(dt, hLift, cruiseH, climbRate, dummyT, curH, curVz);
      phase = (dt < tClimbCont) ? SimPhase::Takeoff : SimPhase::Cruise;
      curHeading = hypot(curVe, curVn) > 0.05 ? simNormDeg(atan2(curVe, curVn) * 180.0 / SimPi) : initDir;
    } else if (tFlight <= tLift + tOut + tFrameHover) {
      // Framing hover with realistic C1 GPS/IMU micro-drift pointing toward building.
      phase = SimPhase::Hover;
      const double dt = tFlight - (tLift + tOut);
      double de, dn, dh, ve, vn, vz;
      simHoverDrift(dt, tFrameHover, hoverAmpH, hoverAmpZ, seed ^ (uint32_t(index) * 17u + 1u), de, dn, dh, ve, vn, vz);
      curE = entryE + de; curN = entryN + dn; curH = fmax(2.0, cruiseH + dh);
      curVe = ve; curVn = vn; curVz = vz;
      curHeading = simNormDeg(atan2(bldgE - entryE, bldgN - entryN) * 180.0 / SimPi);
    } else if (tFlight <= tLift + tOut + tFrameHover + tOrbit) {
      // Cinematic POI orbit around the building!
      phase = SimPhase::Cruise;
      const double dt = tFlight - (tLift + tOut + tFrameHover);
      double p, dpdt;
      simTrapezoid(dt, tOrbit, prof.rampSec, p, dpdt);
      const double ang = entryAngle + orbitArc * p;
      const double dang = orbitArc * dpdt;
      curE = bldgE + orbitR * cos(ang);
      curN = bldgN + orbitR * sin(ang);
      curVe = -orbitR * sin(ang) * dang;
      curVn =  orbitR * cos(ang) * dang;
      curH = cruiseH + (orbitEndH - cruiseH) * p;
      curVz = (orbitEndH - cruiseH) * dpdt;
      curHeading = hypot(curVe, curVn) > 0.05 ? simNormDeg(atan2(curVe, curVn) * 180.0 / SimPi)
                                              : simNormDeg(atan2(bldgE - curE, bldgN - curN) * 180.0 / SimPi);
    } else if (tFlight <= tLift + tOut + tFrameHover + tOrbit + tMidHover) {
      // Hover pause looking at the building after completing orbit, with realistic micro-drift.
      phase = SimPhase::Hover;
      const double dt = tFlight - (tLift + tOut + tFrameHover + tOrbit);
      double de, dn, dh, ve, vn, vz;
      simHoverDrift(dt, tMidHover, hoverAmpH, hoverAmpZ, seed ^ (uint32_t(index) * 17u + 2u), de, dn, dh, ve, vn, vz);
      curE = orbitEndE + de; curN = orbitEndN + dn; curH = fmax(2.0, orbitEndH + dh);
      curVe = ve; curVn = vn; curVz = vz;
      const double bldgDir = simNormDeg(atan2(bldgE - orbitEndE, bldgN - orbitEndN) * 180.0 / SimPi);
      curHeading = simNormDeg(bldgDir + sin(dt * 0.4) * 6.0);
    } else {
      // Extended filming passes (linear reveal/pull-back + hover around building) until return trigger,
      // then smooth Return -> Landing within +-20 m of takeoff -> Ground disarm -> Power Off!
      double cursor = tLift + tOut + tFrameHover + tOrbit + tMidHover;
      double prevE = orbitEndE, prevN = orbitEndN, prevH = orbitEndH;
      double lastHeading = simNormDeg(atan2(bldgE - prevE, bldgN - prevN) * 180.0 / SimPi);
      bool resolved = false;

      constexpr int MaxExtraShots = 12;
      for (int s = 0; s < MaxExtraShots && !resolved; ++s) {
        // Estimate remaining time needed to return, land, and disarm cleanly before targetEndFlight.
        const double retD = hypot(landE - prevE, landN - prevN);
        const double tRetNeed = simClamp(retD / cruiseSpeed + prof.rampSec, 5.5, 55.0);
        const double rthH = fmax(prevH, 24.0);
        const double tLandNeed = simClamp(rthH / descRate, 6.0, 28.0);
        const double finishNeed = tRetNeed + tLandHold + tLandNeed + tDisarmGround;

        if (cursor + 16.0 + finishNeed > targetEndFlight) break;

        // Cinematic linear pass / pull-back / reverse side-track around the building
        const double shotAngle = atan2(prevN - bldgN, prevE - bldgE) + (rng.unit() < 0.5 ? 1.0 : -1.0) * rng.range(0.85, 1.95);
        const double shotMaxR = fmax(orbitR * 1.15, fmin(orbitR * 2.4, areaR * 0.25));
        const double shotR = rng.range(orbitR * 0.85, shotMaxR);
        double nextE = bldgE + shotR * cos(shotAngle);
        double nextN = bldgN + shotR * sin(shotAngle);
        const double clampArea = fmax(12.0, areaR - 5.0);
        const double rnArea = hypot(nextE, nextN);
        if (rnArea > clampArea && rnArea > 1e-3) { nextE *= clampArea / rnArea; nextN *= clampArea / rnArea; }
        const double rnOp = hypot(nextE - opE, nextN - opN);
        if (rnOp > SimMaxPilotRange - 80.0 && rnOp > 1e-3) {
          nextE = opE + (nextE - opE) * ((SimMaxPilotRange - 80.0) / rnOp);
          nextN = opN + (nextN - opN) * ((SimMaxPilotRange - 80.0) / rnOp);
        }
        const double nextH = simClamp(prevH + rng.range(-14.0, 18.0), 15.0, altCap);
        const double passDist = hypot(nextE - prevE, nextN - prevN);
        const double passSpeed = simClamp(rng.range(orbitSpeed, cruiseSpeed), 2.5, prof.cruiseMax);
        const double tPass = simClamp(passDist / passSpeed + prof.rampSec, 6.0, 42.0);
        const double tPause = rng.range(4.0, 12.0);
        const double passDir = passDist > 1e-3 ? simNormDeg(atan2(nextE - prevE, nextN - prevN) * 180.0 / SimPi) : lastHeading;

        if (cursor + tPass + tPause + finishNeed > targetEndFlight + 3.0) break;

        if (tFlight <= cursor + tPass) {
          phase = SimPhase::Cruise;
          double p, dpdt;
          simTrapezoid(tFlight - cursor, tPass, prof.rampSec, p, dpdt);
          curE = prevE + (nextE - prevE) * p;
          curN = prevN + (nextN - prevN) * p;
          curVe = (nextE - prevE) * dpdt;
          curVn = (nextN - prevN) * dpdt;
          curH = prevH + (nextH - prevH) * p;
          curVz = (nextH - prevH) * dpdt;
          curHeading = hypot(curVe, curVn) > 0.05 ? simNormDeg(atan2(curVe, curVn) * 180.0 / SimPi) : passDir;
          resolved = true;
          break;
        }
        cursor += tPass;
        prevE = nextE; prevN = nextN; prevH = nextH; lastHeading = passDir;

        if (tFlight <= cursor + tPause) {
          phase = SimPhase::Hover;
          const double dt = tFlight - cursor;
          double de, dn, dh, ve, vn, vz;
          simHoverDrift(dt, tPause, hoverAmpH, hoverAmpZ, seed ^ (uint32_t(index) * 17u + uint32_t(s + 3)), de, dn, dh, ve, vn, vz);
          curE = prevE + de; curN = prevN + dn; curH = fmax(2.0, prevH + dh);
          curVe = ve; curVn = vn; curVz = vz;
          curHeading = simNormDeg(atan2(bldgE - prevE, bldgN - prevN) * 180.0 / SimPi);
          resolved = true;
          break;
        }
        cursor += tPause;
      }

      if (!resolved) {
        // Return to landing point within +-20 m of takeoff -> hover -> vertical landing -> disarm -> POWER OFF!
        const double rde = landE - prevE, rdn = landN - prevN;
        const double rDist = hypot(rde, rdn);
        const double rthH = fmax(prevH, 24.0);
        const double rthSpeed = simClamp(cruiseSpeed * 0.95, 3.5, prof.cruiseMax);
        const double tReturn = simClamp(rDist / rthSpeed + prof.rampSec, 5.0, 55.0);
        const double tLand = simClamp(rthH / descRate, 5.5, 28.0);
        const double rthDir = rDist > 1e-3 ? simNormDeg(atan2(rde, rdn) * 180.0 / SimPi) : lastHeading;

        if (tFlight <= cursor + tReturn) {
          phase = SimPhase::Return;
          double p, dpdt;
          simTrapezoid(tFlight - cursor, tReturn, prof.rampSec, p, dpdt);
          curE = prevE + rde * p;
          curN = prevN + rdn * p;
          curVe = rde * dpdt;
          curVn = rdn * dpdt;
          curH = prevH + (rthH - prevH) * p;
          curVz = (rthH - prevH) * dpdt;
          curHeading = hypot(curVe, curVn) > 0.05 ? simNormDeg(atan2(curVe, curVn) * 180.0 / SimPi) : rthDir;
        } else if (tFlight <= cursor + tReturn + tLandHold) {
          phase = SimPhase::Hover;
          const double dt = tFlight - (cursor + tReturn);
          double de, dn, dh, ve, vn, vz;
          simHoverDrift(dt, tLandHold, hoverAmpH * 0.65, hoverAmpZ * 0.65, seed ^ (uint32_t(index) * 17u + 99u), de, dn, dh, ve, vn, vz);
          curE = landE + de; curN = landN + dn; curH = fmax(2.0, rthH + dh);
          curVe = ve; curVn = vn; curVz = vz;
          curHeading = rthDir;
        } else if (tFlight < cursor + tReturn + tLandHold + tLand) {
          phase = SimPhase::Landing;
          double p, dpdt;
          simTrapezoid(tFlight - (cursor + tReturn + tLandHold), tLand, 2.0, p, dpdt);
          curE = landE; curN = landN;
          curH = fmax(0.0, rthH * (1.0 - p));
          curVz = -rthH * dpdt;
          curHeading = rthDir;
        } else if (tFlight < cursor + tReturn + tLandHold + tLand + tDisarmGround) {
          phase = SimPhase::Landed;
          curE = landE; curN = landN; curH = 0.0;
          curHeading = rthDir;
        } else {
          // Disarmed & powered off: stops emitting RID!
          phase = SimPhase::Off;
          curE = landE; curN = landN; curH = 0.0;
          curHeading = rthDir;
        }
      }
    }
  }

  // Live operator position: starts 1.2..4.8 m from takeoff at t=0, then slowly strolls
  // while tracking the aircraft and drifts back near landing pad when flight completes.
  double curOpE = opE, curOpN = opN;
  if (elapsed > d.onlineMs) {
    const double tFlight = double(elapsed - d.onlineMs) / 1000.0;
    const double fade = (phase == SimPhase::Landed || phase == SimPhase::Off) ? 0.25 : 1.0;
    const double env = fmin(1.0, tFlight / 8.0) * fade;
    const double walkS = walkRange * env * (0.65 * sin(walkW * tFlight + walkPhase) + 0.35 * sin(walkW * 0.47 * tFlight + walkPhase * 1.7));
    const double walkCross = walkRange * 0.35 * env * sin(walkW * 0.73 * tFlight + walkPhase + 1.1);
    curOpE = opE + walkS * sin(walkDir) + walkCross * cos(walkDir);
    curOpN = opN + walkS * cos(walkDir) - walkCross * sin(walkDir);
    const double rCurOp = hypot(curOpE, curOpN);
    if (rCurOp > pilotMaxR && rCurOp > 1e-3) { curOpE *= pilotMaxR / rCurOp; curOpN *= pilotMaxR / rCurOp; }
  }
  double unusedE, unusedN;
  simProject(cfg.centerLat, cfg.centerLon, curOpE, curOpN, 0, 0, d.flight.opLat, d.flight.opLon, unusedE, unusedN);
  simProject(cfg.centerLat, cfg.centerLon, toE, toN, 0, 0, d.takeoffLat, d.takeoffLon, unusedE, unusedN);
  d.opTakeoffDistM = float(hypot(curOpE - toE, curOpN - toN));

  double ve = 0.0, vn = 0.0;
  simProject(cfg.centerLat, cfg.centerLon, curE, curN, curVe, curVn, d.flight.lat, d.flight.lon, ve, vn);
  const bool onGround = (phase == SimPhase::Ground || phase == SimPhase::Landed || phase == SimPhase::Off);
  const double tSec = double(elapsed) / 1000.0;
  d.phase = phase;
  d.broadcasting = (elapsed >= d.onlineMs) && (phase != SimPhase::Off);
  d.flight.height = onGround ? 0.0f : float(fmax(0.0, curH));
  d.flight.altitude = d.takeoffAltitude + d.flight.height;
  // Physically consistent barometric altitude: local QNH + per-unit bias + slow thermal drift + height.
  const double baroThermalM = 0.35 * sin(tSec / 47.0 + baroPhase);
  d.pressureAltitude = float(double(d.flight.altitude) + regionalQnhM + baroBiasM + baroThermalM);
  const double distToBldg = hypot(curE - bldgE, curN - bldgN);
  d.accuracy = simDynamicAccuracy(seed, index, tSec, double(d.flight.height), distToBldg, prof.rtkCapable);

  d.speed = onGround ? 0.0f : float(hypot(ve, vn));
  d.verticalSpeed = onGround ? 0.0f : float(curVz);
  // Real flight controllers align COG heading with ground velocity once moving (> 0.45 m/s),
  // and hold smooth nose/framing orientation during gentle hover drift.
  d.heading = float((!onGround && hypot(ve, vn) > 0.45) ? simNormDeg(atan2(ve, vn) * 180.0 / SimPi) : simNormDeg(curHeading));
  d.flight.speed = d.speed;
  d.flight.verticalSpeed = d.verticalSpeed;
  d.flight.heading = d.heading;

  simFillMacs(seed, index, d.model, d.wifiMac, d.bleMac);
  // Realistic Beacon SSID distribution: ~65% hidden empty SSID (typical DJI RID), ~35% RID-<SN tail>.
  if ((idRng.next() % 100u) < 35u) {
    const size_t snL = strlen(d.flight.uasId);
    snprintf(d.beaconSsid, sizeof(d.beaconSsid), "RID-%s", snL > 6 ? d.flight.uasId + snL - 6 : d.flight.uasId);
  } else {
    d.beaconSsid[0] = 0;
  }
  return valid(d.flight);
}
// Compatibility for packet fixtures; production uses the complete configuration.
inline bool simulatedDevice(uint32_t seed,uint16_t index,uint32_t elapsed,SimDevice &d) {
  SimConfig c;c.seed=seed;return simulatedDevice(c,index,elapsed,d);
}
struct SimMessages {
  static constexpr size_t Count=5, PackSize=3+Count*25, AdSize=6+PackSize, IeSize=7+PackSize, MaxExtAdSize=248;
  uint8_t data[Count][25]{};
  uint8_t gbData[96]{};
  size_t gbLen = 0;
  TxStandard std = TxStandard::Astm;
  bool build(const SimDevice &d, bool takeoff, const TelemetryTime &time = {}, TxStandard standard = TxStandard::Astm) {
    std = standard;
    Messages base;if (!base.build(d.flight,time,TxStandard::Astm,&d.accuracy,d.pressureAltitude)) return false;
    memcpy(data,base.data,sizeof(base.data));
    ODID_System_data system;odid_initSystemData(&system);
    system.OperatorLocationType=takeoff?ODID_OPERATOR_LOCATION_TYPE_TAKEOFF:ODID_OPERATOR_LOCATION_TYPE_LIVE_GNSS;
    system.OperatorLatitude=takeoff?d.takeoffLat:d.flight.opLat;
    system.OperatorLongitude=takeoff?d.takeoffLon:d.flight.opLon;
    system.OperatorAltitudeGeo=takeoff?d.takeoffAltitude:d.flight.opAltitude;
    system.Timestamp=time.valid()?time.since2019:0;
    ODID_SelfID_data self;odid_initSelfIDData(&self);
    snprintf(self.Desc,sizeof(self.Desc),"SIM|%s",d.model);
    if (encodeSystemMessage(reinterpret_cast<ODID_System_encoded *>(data[2]),&system)!=ODID_SUCCESS ||
        encodeSelfIDMessage(reinterpret_cast<ODID_SelfID_encoded *>(data[4]),&self)!=ODID_SUCCESS) return false;
    if (std == TxStandard::Gb42590) {
      for (size_t i = 0; i < Count; ++i) data[i][0] = uint8_t((data[i][0] & 0xF0u) | 0x01u);
    }
    gbLen = buildGb46750Payload(d.flight, system.OperatorLatitude, system.OperatorLongitude,
                                system.OperatorAltitudeGeo, takeoff, d.model, time, gbData, sizeof(gbData),
                                &d.accuracy, d.pressureAltitude);
    if ((std == TxStandard::Gb46750 || std == TxStandard::Dual) && !gbLen) return false;
    return true;
  }
  void pack(uint8_t *out) const {
    out[0] = (std == TxStandard::Gb42590) ? 0xF1u : 0xF2u;
    out[1] = 25; out[2] = Count; memcpy(out+3,data,sizeof(data));
  }
  void ble(uint8_t *out,uint8_t counter) const {
    const uint8_t prefix[]={uint8_t(AdSize-1),0x16,0xFA,0xFF,0x0D};
    memcpy(out,prefix,5);out[5]=counter;pack(out+6);
  }
  size_t blePayload(uint8_t *out, uint8_t counter) const {
    size_t pos = 0;
    if (std != TxStandard::Gb46750) {
      ble(out, counter);
      pos += AdSize;
    }
    if ((std == TxStandard::Gb46750 || std == TxStandard::Dual) && gbLen) {
      out[pos++] = uint8_t(5 + gbLen);
      out[pos++] = 0x16; out[pos++] = 0xFA; out[pos++] = 0xFF; out[pos++] = 0x0D;
      out[pos++] = counter;
      memcpy(out + pos, gbData, gbLen);
      pos += gbLen;
    }
    return pos;
  }
  void wifi(uint8_t *out,uint8_t counter) const {
    const uint8_t prefix[]={0xDD,uint8_t(IeSize-2),0xFA,0x0B,0xBC,0x0D};
    memcpy(out,prefix,6);out[6]=counter;pack(out+7);
  }
  size_t wifiGb(uint8_t *out, uint8_t counter) const {
    if (!gbLen) return 0;
    out[0] = 0xDD; out[1] = uint8_t(5 + gbLen);
    out[2] = 0xFA; out[3] = 0x0B; out[4] = 0xBC; out[5] = 0x0D; out[6] = counter;
    memcpy(out + 7, gbData, gbLen);
    return 7 + gbLen;
  }
};
// Complete beacon without FCS. No authentication, data, or disconnection frames.
inline size_t simulatedBeaconRawIe(uint8_t *out,size_t capacity,const uint8_t mac[6],
                                   const uint8_t *ie,size_t ieLen,uint32_t elapsed,uint8_t channel=6,
                                   const char *ssid = "") {
  const size_t ssidLen = ssid ? strnlen(ssid, 32) : 0;
  const size_t size = 36+2+ssidLen+3+3+6+ieLen;
  if(!out || !ie || !ieLen || capacity<size || channel<1 || channel>13)return 0;
  memset(out,0,size);out[0]=0x80;memset(out+4,0xFF,6);
  memcpy(out+10,mac,6);memcpy(out+16,mac,6);
  uint64_t timestamp=uint64_t(elapsed)*1000;
  for(int i=0;i<8;++i)out[24+i]=uint8_t(timestamp>>(8*i));
  out[32]=0xE8;out[33]=0x03; // nominal beacon interval, 1000 TU
  out[34]=0x01; // ESS capability, no privacy bit; synthetic beacon only
  size_t p=36;out[p++]=0;out[p++]=uint8_t(ssidLen);if(ssidLen){memcpy(out+p,ssid,ssidLen);p+=ssidLen;}
  out[p++]=1;out[p++]=1;out[p++]=0x82; // 1 Mbps basic rate
  out[p++]=3;out[p++]=1;out[p++]=channel;
  const uint8_t tim[]={5,4,0,1,0,0};memcpy(out+p,tim,sizeof(tim));p+=sizeof(tim);
  memcpy(out+p,ie,ieLen);return p+ieLen;
}
inline size_t simulatedBeacon(uint8_t *out,size_t capacity,const SimDevice &d,const SimMessages &m,
                              uint8_t counter,uint32_t elapsed,uint8_t channel=6) {
  uint8_t ie[SimMessages::IeSize];m.wifi(ie,counter);
  return simulatedBeaconRawIe(out,capacity,d.wifiMac,ie,SimMessages::IeSize,elapsed,channel,d.beaconSsid);
}
inline size_t simulatedGbBeacon(uint8_t *out,size_t capacity,const SimDevice &d,const SimMessages &m,
                                uint8_t counter,uint32_t elapsed,uint8_t channel=6) {
  uint8_t ie[108];const size_t ieLen=m.wifiGb(ie,counter);
  return simulatedBeaconRawIe(out,capacity,d.wifiMac,ie,ieLen,elapsed,channel,d.beaconSsid);
}
struct SimCursor {
  uint16_t index=0;
  uint32_t slots=0,cycles=0,cycleStarted=0,lastCycleMs=0;
  uint16_t unique=0;
  // Independent per-aircraft monotonic sequence counters (+1 mod 256 per emission, never skipping).
  uint8_t counters[SimCount]{};
  uint8_t gbCounters[SimCount]{};
  uint8_t nextCounter(uint16_t idx, bool gb = false) {
    if (idx >= SimCount) return uint8_t(cycles);
    return gb ? gbCounters[idx]++ : counters[idx]++;
  }
  bool sendTakeoff() const { return (cycles % 3) == 1; }
  void advance(uint32_t now, uint16_t activeCount = SimCount) {
    if (++index >= activeCount) {
      index = 0;
      ++cycles;
      lastCycleMs = uint32_t(now - cycleStarted);
      cycleStarted = now;
    }
  }
  void sent(uint32_t now, uint16_t activeCount = SimCount) {
    ++slots;
    if (index + 1 > unique) unique = index + 1;
    advance(now, activeCount);
  }
};
} // namespace lab
