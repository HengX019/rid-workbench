#pragma once
#include "tx_codec.h"
#include "model_codes.h"
#include <stdio.h>

namespace lab {
constexpr uint16_t SimCount = 100;
constexpr double SimRadius = 10000.0, SimPi = 3.14159265358979323846, SimEarth = 6378137.0;
// Single slot per active drone per cycle (operator / takeoff alternate across cycles):
// 100 drones -> ~0.8 s Wi-Fi cycle (~1.25 Hz), ~3.5 s BLE 5 cycle (vs 16 s previously).
constexpr uint32_t SimWifiSlotMs = 8, SimBleSlotMs = 35;
// Wire labels fit Self-ID's 23-byte field including the explicit SIM| prefix.
constexpr const char *SimModels[] = {"mini5pro","air3s","mavic4pro","antigravitya1",
  "evolite","mini4pro","air3","mavic3pro","evoiipro","avata2",
  "avata360","mavic3","litox1","lito1","neo2",
  "neo","mini3pro","mavic3classic","air2s","avata"};
constexpr uint8_t SimModelCount = sizeof(SimModels)/sizeof(SimModels[0]);
inline bool knownSimModel(const char *s) { for(auto name:SimModels)if(!strcmp(name,s))return true;return false; }
inline const char *simModelPrefix(const char *model) {
  for(const auto &entry:rid::SerialModels)
    if(entry.model[0] && !strcmp(entry.model,model))return entry.prefix;
  return nullptr;
}
inline bool validSimCount(uint16_t n) { return n==1 || n==10 || n==20 || n==50 || n==100; }
enum class SimPhase : uint8_t { Ground = 0, Takeoff = 1, Cruise = 2, Hover = 3, Return = 4, Landing = 5, Landed = 6 };
inline const char *simPhaseName(SimPhase p) {
  switch (p) {
    case SimPhase::Ground:  return "ground";
    case SimPhase::Takeoff: return "takeoff";
    case SimPhase::Cruise:  return "cruise";
    case SimPhase::Hover:   return "hover";
    case SimPhase::Return:  return "return";
    case SimPhase::Landing: return "landing";
    case SimPhase::Landed:  return "landed";
  }
  return "ground";
}
struct SimConfig {
  uint32_t seed = 1;
  uint16_t duration = 60, count = 100;
  double centerLat = 31.2300, centerLon = 121.4700;
  int8_t model = -1; // -1 = balanced, seed-shuffled model labels
  bool wifi = true, ble = true;
};
inline bool valid(const SimConfig &c) {
  return c.seed && c.duration >= 30 && c.duration <= 600 && (c.wifi || c.ble) &&
    validSimCount(c.count) && isfinite(c.centerLat) && isfinite(c.centerLon) &&
    fabs(c.centerLat)<=85 && fabs(c.centerLon)<=180 && c.model>=-1 && c.model<SimModelCount;
}
// Staggered online (arming / motor-spinup) schedule in index order.
// Radio schedulers skip drones before simOnlineMs so a drone's VERY FIRST packet
// is always emitted right at arming (height ~= 0 m) and climbs smoothly from there.
inline uint32_t simOnlineSpanMs(const SimConfig &c) {
  if (c.count <= 1) return 0;
  const double target = c.count <= 20 ? double(c.count) * 180.0 : 10000.0;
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
  // Cap single-drone rate around 4 Hz (250 ms) while allowing large fleets to run at full radio cadence.
  const uint32_t target = 1000 / (n < 4 ? 4 : n);
  return target > minimum ? target : minimum;
}
struct SimDevice {
  Config flight;
  char model[21]{};
  double takeoffLat = 0, takeoffLon = 0;
  float takeoffAltitude = 0;
  float speed = 0, verticalSpeed = 0, heading = 0;
  float opTakeoffDistM = 0;
  uint32_t onlineMs = 0;
  SimPhase phase = SimPhase::Ground;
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
  double cruiseMin, cruiseMax, climbMin, climbMax, descMin, descMax, altMin, altMax;
};
inline SimProfile simModelProfile(const char *model) {
  if (!strncmp(model, "avata", 5)) return {8.5, 14.5, 2.8, 4.4, 2.4, 3.6, 25.0, 82.0};
  if (!strncmp(model, "mini", 4) || !strncmp(model, "neo", 3) || !strncmp(model, "lito", 4))
    return {4.5, 9.2, 2.0, 3.2, 1.8, 2.8, 28.0, 96.0};
  return {5.8, 12.2, 2.4, 3.8, 2.0, 3.2, 36.0, 118.0};
}
inline bool simulatedDevice(const SimConfig &cfg, uint16_t index, uint32_t elapsed, SimDevice &d) {
  if (!valid(cfg) || index >= cfg.count) return false;
  const uint32_t seed = cfg.seed;
  d = SimDevice{};
  d.onlineMs = simOnlineMs(cfg, index);
  snprintf(d.flight.operatorId, sizeof(d.flight.operatorId), "SIM-OP-%03u", unsigned(index + 1));
  // Coprime permutation of 0..99: twenty models each occur five times in mixed fleets.
  const unsigned model = cfg.model < 0 ? (((index * 37 + seed % 100) % 100) % SimModelCount) : unsigned(cfg.model);
  snprintf(d.model, sizeof(d.model), "%s", SimModels[model]);
  if (const char *prefix = simModelPrefix(d.model))
    snprintf(d.flight.uasId, sizeof(d.flight.uasId), "%sI%08lX%03u", prefix, (unsigned long)seed, unsigned(index + 1));
  else
    snprintf(d.flight.uasId, sizeof(d.flight.uasId), "SIM-%08lX-%03u", (unsigned long)seed, unsigned(index + 1));

  // Natural pilot distribution inside 10 km: 7 scenic clusters (~65%) + free background scatter (~35%).
  SimRng globalRng(seed, 0xA11CEu);
  constexpr int ClusterCount = 7;
  double clusterE[ClusterCount]{}, clusterN[ClusterCount]{}, clusterSpread[ClusterCount]{};
  for (int k = 0; k < ClusterCount; ++k) {
    const double cr = globalRng.range(700.0, 7400.0);
    const double ca = globalRng.range(0.0, 2.0 * SimPi);
    clusterE[k] = cr * cos(ca);
    clusterN[k] = cr * sin(ca);
    clusterSpread[k] = globalRng.range(450.0, 1750.0);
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
      const double r = 8700.0 * sqrt(rng.unit());
      const double a = rng.range(0.0, 2.0 * SimPi);
      opE = r * cos(a);
      opN = r * sin(a);
    }
    const double rOp = hypot(opE, opN);
    if (rOp > 9000.0) { opE *= 9000.0 / rOp; opN *= 9000.0 / rOp; }
  }

  // Takeoff point sits near operator GPS within (1.2 m .. 4.8 m), random direction, never overlapping.
  const double opDist = rng.range(1.2, 4.8);
  const double opAngle = rng.range(0.0, 2.0 * SimPi);
  const double toE = opE + opDist * sin(opAngle);
  const double toN = opN + opDist * cos(opAngle);
  d.opTakeoffDistM = float(opDist);

  double unusedE, unusedN;
  simProject(cfg.centerLat, cfg.centerLon, opE, opN, 0, 0, d.flight.opLat, d.flight.opLon, unusedE, unusedN);
  simProject(cfg.centerLat, cfg.centerLon, toE, toN, 0, 0, d.takeoffLat, d.takeoffLon, unusedE, unusedN);
  d.takeoffAltitude = 10.0f + float(int(rng.range(0.0, 36.0))) * 0.5f;
  d.flight.opAltitude = d.takeoffAltitude + 1.5f;

  // Realistic human-pilot flight plan starting IMMEDIATELY at onlineMs (motor arming):
  // 1) Constant-acceleration liftoff (0 .. tLift ~1.6-2.5s): clears ground to ~2.5-4.5 m
  // 2) Diagonal climb-out (leg 0): simultaneously climbs to cruiseH AND flies outward to WP1
  // 3) Purposeful multi-leg waypoint flight with hover pauses (5-18s) & altitude adjustments
  // 4) Optional late-stage Return-to-Home (~45% on >= 55 s runs) -> vertical landing -> landed.
  const SimProfile prof = simModelProfile(d.model);
  const double dur = double(cfg.duration);
  const double climbRate = rng.range(prof.climbMin, prof.climbMax);
  const double descRate = rng.range(prof.descMin, prof.descMax);
  const double baseCruiseSpeed = rng.range(prof.cruiseMin, prof.cruiseMax);
  const double altCap = dur <= 40.0 ? fmin(prof.altMax, 52.0) : prof.altMax;
  const double altFloor = fmin(prof.altMin, altCap - 6.0);
  const double cruiseH = rng.range(altFloor, altCap);
  const double tLift = rng.range(1.6, 2.5);
  const double accelZ = climbRate / tLift; // constant upward acceleration ~1.0 .. 2.2 m/s^2
  const double hLift = 0.5 * accelZ * tLift * tLift;
  double tClimbCont = 0.0, tmpH = 0.0, tmpVz = 0.0;
  simClimbContinuation(0.0, hLift, cruiseH, climbRate, tClimbCont, tmpH, tmpVz);

  // Mission style: 0=sightseeing polyline, 1=out-and-back photo, 2=multi-stop inspection, 3=long straight run
  const uint32_t style = rng.next() % 4u;
  const double maxRangeFromHome = style == 3 ? 760.0 : style == 2 ? 360.0 : 540.0;
  const bool willRth = (dur >= 55.0) && (rng.unit() < 0.45);
  const double rthTriggerAt = dur * rng.range(0.45, 0.68);

  double bearing = rng.range(0.0, 2.0 * SimPi);
  const double initHeading = simNormDeg(bearing * 180.0 / SimPi);

  double curE = toE, curN = toN, curH = 0.0;
  double curVe = 0.0, curVn = 0.0, curVz = 0.0;
  double curHeading = initHeading;
  SimPhase phase = SimPhase::Ground;

  // Before arming (or at preview elapsed==0), aircraft sits on ground at takeoff pad.
  if (elapsed == 0 || elapsed <= d.onlineMs) {
    phase = SimPhase::Ground;
    curE = toE; curN = toN; curH = 0.0;
    curVe = 0.0; curVn = 0.0; curVz = 0.0;
    curHeading = initHeading;
  } else {
    const double tFlight = double(elapsed - d.onlineMs) / 1000.0;
    if (tFlight <= tLift) {
      // Immediate constant-acceleration liftoff from height=0 right after arming.
      phase = SimPhase::Takeoff;
      curE = toE; curN = toN;
      curH = 0.5 * accelZ * tFlight * tFlight;
      curVz = accelZ * tFlight;
      curHeading = initHeading;
    } else {
      double cursor = tLift;
      bool resolved = false;
      double prevE = toE, prevN = toN, prevH = cruiseH, lastHeading = initHeading;

      constexpr int MaxLegs = 30;
      for (int k = 0; k < MaxLegs && !resolved; ++k) {
        double dist = 0.0;
        if (style == 0) {
          if (k > 0) bearing += (rng.unit() < 0.5 ? 1.0 : -1.0) * rng.range(0.55, 1.85);
          dist = rng.range(dur <= 40.0 ? 70.0 : 120.0, dur <= 40.0 ? 180.0 : 380.0);
        } else if (style == 1) {
          if (k % 3 == 0) dist = rng.range(dur <= 40.0 ? 90.0 : 170.0, dur <= 40.0 ? 210.0 : 460.0);
          else if (k % 3 == 1) { bearing += (rng.unit() < 0.5 ? 1.0 : -1.0) * rng.range(1.2, 1.9); dist = rng.range(60.0, 190.0); }
          else { bearing = atan2(toE - prevE, toN - prevN) + rng.range(-0.35, 0.35); dist = fmin(hypot(toE - prevE, toN - prevN) * 0.7, 320.0); }
        } else if (style == 2) {
          if (k > 0) bearing += rng.range(-2.1, 2.1);
          dist = rng.range(60.0, 220.0);
        } else {
          if (k > 0) bearing += (rng.unit() < 0.5 ? 1.0 : -1.0) * rng.range(0.35, 1.25);
          dist = rng.range(dur <= 40.0 ? 100.0 : 220.0, dur <= 40.0 ? 230.0 : 620.0);
        }
        double nextE = prevE + dist * sin(bearing);
        double nextN = prevN + dist * cos(bearing);
        const double dhHome = hypot(nextE - toE, nextN - toN);
        if (dhHome > maxRangeFromHome) {
          bearing = atan2(toE - prevE, toN - prevN) + rng.range(-0.85, 0.85);
          dist = rng.range(90.0, 300.0);
          nextE = prevE + dist * sin(bearing);
          nextN = prevN + dist * cos(bearing);
          const double dh2 = hypot(nextE - toE, nextN - toN);
          if (dh2 > maxRangeFromHome) {
            nextE = toE + (nextE - toE) * (maxRangeFromHome / dh2);
            nextN = toN + (nextN - toN) * (maxRangeFromHome / dh2);
          }
        }
        const double rc = hypot(nextE, nextN);
        if (rc > 9700.0) { nextE *= 9700.0 / rc; nextN *= 9700.0 / rc; }

        const double de = nextE - prevE, dn = nextN - prevN;
        const double stepDist = hypot(de, dn);
        const double legSpeed = simClamp(baseCruiseSpeed * rng.range(0.75, 1.15), 3.0, 16.0);
        double legDur = simClamp((stepDist / legSpeed) + 2.6, 5.0, 62.0);
        // Leg 0 is diagonal climb-out: ensure leg lasts at least as long as the climb to cruiseH.
        if (k == 0 && legDur < tClimbCont + 1.0) legDur = tClimbCont + 1.0;
        const double legBow = (rng.unit() < 0.6) ? (rng.range(-1.0, 1.0) * fmin(16.0, stepDist * 0.045)) : 0.0;
        const double deltaH = (k == 0) ? 0.0 : ((rng.unit() < 0.65) ? rng.range(-18.0, 22.0) : 0.0);
        const double nextH = (k == 0) ? cruiseH : simClamp(prevH + deltaH, 20.0, altCap);
        const double hoverDur = style == 2 ? rng.range(7.0, 18.0) : rng.range(dur <= 40.0 ? 3.5 : 5.0, dur <= 40.0 ? 8.0 : 16.0);
        const double hoverPan = (rng.unit() < 0.55) ? rng.range(-10.0, 10.0) : 0.0;

        const double legDir = stepDist > 1e-3 ? simNormDeg(atan2(de, dn) * 180.0 / SimPi) : lastHeading;
        const double nx = stepDist > 1e-3 ? -dn / stepDist : 0.0;
        const double ny = stepDist > 1e-3 ?  de / stepDist : 0.0;

        if (tFlight <= cursor + legDur) {
          const double dt = tFlight - cursor;
          double p, dpdt;
          simTrapezoid(dt, legDur, 2.8, p, dpdt);
          const double bow = legBow * sin(SimPi * p);
          const double dbow = legBow * SimPi * cos(SimPi * p) * dpdt;
          curE = prevE + de * p + nx * bow;
          curN = prevN + dn * p + ny * bow;
          curVe = de * dpdt + nx * dbow;
          curVn = dn * dpdt + ny * dbow;
          if (k == 0) {
            // Simultaneous climb + outward flight!
            double dummyT;
            simClimbContinuation(dt, hLift, cruiseH, climbRate, dummyT, curH, curVz);
            phase = (dt < tClimbCont) ? SimPhase::Takeoff : SimPhase::Cruise;
          } else {
            curH = prevH + (nextH - prevH) * p;
            curVz = (nextH - prevH) * dpdt;
            phase = SimPhase::Cruise;
          }
          curHeading = hypot(curVe, curVn) > 0.05 ? simNormDeg(atan2(curVe, curVn) * 180.0 / SimPi) : legDir;
          resolved = true;
          break;
        }
        cursor += legDur;
        prevE = nextE; prevN = nextN; prevH = nextH; lastHeading = legDir;

        if (tFlight <= cursor + hoverDur) {
          phase = SimPhase::Hover;
          curE = prevE; curN = prevN; curH = prevH;
          curVe = 0.0; curVn = 0.0; curVz = 0.0;
          curHeading = simNormDeg(lastHeading + hoverPan * (tFlight - cursor));
          resolved = true;
          break;
        }
        cursor += hoverDur;
        lastHeading = simNormDeg(lastHeading + hoverPan * hoverDur);

        const double totalElapsedAtCursor = double(d.onlineMs) / 1000.0 + cursor;
        if (willRth && totalElapsedAtCursor >= rthTriggerAt) {
          const double rde = toE - prevE, rdn = toN - prevN;
          const double rDist = hypot(rde, rdn);
          const double rthH = fmax(prevH, 32.0);
          const double rthSpeed = simClamp(baseCruiseSpeed * 0.95, 4.0, 12.0);
          const double tReturn = simClamp((rDist / rthSpeed) + 2.6, 5.0, 55.0);
          const double tRthHold = 2.0;
          const double tLand = simClamp(rthH / descRate, 6.0, 30.0);
          const double rthDir = rDist > 1e-3 ? simNormDeg(atan2(rde, rdn) * 180.0 / SimPi) : lastHeading;

          if (tFlight <= cursor + tReturn) {
            phase = SimPhase::Return;
            double p, dpdt;
            simTrapezoid(tFlight - cursor, tReturn, 2.6, p, dpdt);
            curE = prevE + rde * p;
            curN = prevN + rdn * p;
            curVe = rde * dpdt;
            curVn = rdn * dpdt;
            curH = prevH + (rthH - prevH) * p;
            curVz = (rthH - prevH) * dpdt;
            curHeading = hypot(curVe, curVn) > 0.05 ? simNormDeg(atan2(curVe, curVn) * 180.0 / SimPi) : rthDir;
          } else if (tFlight <= cursor + tReturn + tRthHold) {
            phase = SimPhase::Hover;
            curE = toE; curN = toN; curH = rthH;
            curHeading = rthDir;
          } else if (tFlight < cursor + tReturn + tRthHold + tLand) {
            phase = SimPhase::Landing;
            double p, dpdt;
            simTrapezoid(tFlight - (cursor + tReturn + tRthHold), tLand, 2.2, p, dpdt);
            curE = toE; curN = toN;
            curH = fmax(0.0, rthH * (1.0 - p));
            curVz = -rthH * dpdt;
            curHeading = rthDir;
          } else {
            phase = SimPhase::Landed;
            curE = toE; curN = toN; curH = 0.0;
            curVe = 0.0; curVn = 0.0; curVz = 0.0;
            curHeading = rthDir;
          }
          resolved = true;
          break;
        }
      }

      if (!resolved) {
        phase = SimPhase::Hover;
        curE = prevE; curN = prevN; curH = prevH;
        curVe = 0.0; curVn = 0.0; curVz = 0.0;
        curHeading = lastHeading;
      }
    }
  }

  double ve = 0.0, vn = 0.0;
  simProject(cfg.centerLat, cfg.centerLon, curE, curN, curVe, curVn, d.flight.lat, d.flight.lon, ve, vn);
  const bool onGround = (phase == SimPhase::Ground || phase == SimPhase::Landed);
  d.phase = phase;
  d.flight.height = onGround ? 0.0f : float(fmax(0.0, curH));
  d.flight.altitude = d.takeoffAltitude + d.flight.height;
  d.speed = onGround ? 0.0f : float(hypot(ve, vn));
  d.verticalSpeed = onGround ? 0.0f : float(curVz);
  d.heading = float((!onGround && hypot(ve, vn) > 0.05) ? simNormDeg(atan2(ve, vn) * 180.0 / SimPi) : simNormDeg(curHeading));
  d.flight.speed = d.speed;
  d.flight.verticalSpeed = d.verticalSpeed;
  d.flight.heading = d.heading;

  const uint8_t mac[6] = {0x02, uint8_t(seed >> 16), uint8_t(seed >> 8), uint8_t(seed), 0x53, uint8_t(index)};
  memcpy(d.wifiMac, mac, 6);
  memcpy(d.bleMac, mac, 6);
  d.bleMac[0] = 0xC2;
  return valid(d.flight);
}
// Compatibility for packet fixtures; production uses the complete configuration.
inline bool simulatedDevice(uint32_t seed,uint16_t index,uint32_t elapsed,SimDevice &d) {
  SimConfig c;c.seed=seed;return simulatedDevice(c,index,elapsed,d);
}
struct SimMessages {
  static constexpr size_t Count=5, PackSize=3+Count*25, AdSize=6+PackSize, IeSize=7+PackSize;
  uint8_t data[Count][25]{};
  bool build(const SimDevice &d, bool takeoff, const TelemetryTime &time = {}) {
    Messages base;if (!base.build(d.flight,time)) return false;
    memcpy(data,base.data,sizeof(base.data));
    ODID_System_data system;odid_initSystemData(&system);
    system.OperatorLocationType=takeoff?ODID_OPERATOR_LOCATION_TYPE_TAKEOFF:ODID_OPERATOR_LOCATION_TYPE_FIXED;
    system.OperatorLatitude=takeoff?d.takeoffLat:d.flight.opLat;
    system.OperatorLongitude=takeoff?d.takeoffLon:d.flight.opLon;
    system.OperatorAltitudeGeo=takeoff?d.takeoffAltitude:d.flight.opAltitude;
    system.Timestamp=time.valid()?time.since2019:0;
    ODID_SelfID_data self;odid_initSelfIDData(&self);
    snprintf(self.Desc,sizeof(self.Desc),"SIM|%s",d.model);
    return encodeSystemMessage(reinterpret_cast<ODID_System_encoded *>(data[2]),&system)==ODID_SUCCESS &&
      encodeSelfIDMessage(reinterpret_cast<ODID_SelfID_encoded *>(data[4]),&self)==ODID_SUCCESS;
  }
  void pack(uint8_t *out) const {out[0]=0xF2;out[1]=25;out[2]=Count;memcpy(out+3,data,sizeof(data));}
  void ble(uint8_t *out,uint8_t counter) const {
    const uint8_t prefix[]={uint8_t(AdSize-1),0x16,0xFA,0xFF,0x0D};
    memcpy(out,prefix,5);out[5]=counter;pack(out+6);
  }
  void wifi(uint8_t *out,uint8_t counter) const {
    const uint8_t prefix[]={0xDD,uint8_t(IeSize-2),0xFA,0x0B,0xBC,0x0D};
    memcpy(out,prefix,6);out[6]=counter;pack(out+7);
  }
};
// Complete beacon without FCS. No authentication, data, or disconnection frames.
inline size_t simulatedBeacon(uint8_t *out,size_t capacity,const SimDevice &d,const SimMessages &m,
                              uint8_t counter,uint32_t elapsed,uint8_t channel=6) {
  constexpr size_t size=36+2+13+3+3+6+SimMessages::IeSize;
  if(!out || capacity<size || channel<1 || channel>13)return 0;
  memset(out,0,size);out[0]=0x80;memset(out+4,0xFF,6);
  memcpy(out+10,d.wifiMac,6);memcpy(out+16,d.wifiMac,6);
  uint64_t timestamp=uint64_t(elapsed)*1000;
  for(int i=0;i<8;++i)out[24+i]=uint8_t(timestamp>>(8*i));
  out[32]=0xE8;out[33]=0x03; // nominal beacon interval, 1000 TU
  out[34]=0x01; // ESS capability, no privacy bit; synthetic beacon only
  size_t p=36;out[p++]=0;out[p++]=13;memcpy(out+p,"RID-SIMULATED",13);p+=13;
  out[p++]=1;out[p++]=1;out[p++]=0x82; // 1 Mbps basic rate
  out[p++]=3;out[p++]=1;out[p++]=channel;
  const uint8_t tim[]={5,4,0,1,0,0};memcpy(out+p,tim,sizeof(tim));p+=sizeof(tim);
  m.wifi(out+p,counter);return p+SimMessages::IeSize;
}
struct SimCursor {
  uint16_t index=0;
  uint32_t slots=0,cycles=0,cycleStarted=0,lastCycleMs=0;
  uint16_t unique=0;
  // Alternate Operator (FIXED) and Takeoff across cycles so each drone gets 2x faster GPS updates!
  // Cycle 0: FIXED (operator), Cycle 1: TAKEOFF, Cycle 2: FIXED, Cycle 3: FIXED, Cycle 4: TAKEOFF...
  bool sendTakeoff() const { return (cycles % 3) == 1; }
  void sent(uint32_t now, uint16_t activeCount = SimCount) {
    ++slots;
    if (index + 1 > unique) unique = index + 1;
    if (++index >= activeCount) {
      index = 0;
      ++cycles;
      lastCycleMs = uint32_t(now - cycleStarted);
      cycleStarted = now;
    }
  }
};
} // namespace lab
