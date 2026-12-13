#include "tx_codec.h"
#include "simulation.h"
#include <cassert>
#include <cstdio>
#include <limits>
#include <set>
#include <string>
#include <type_traits>

static ODID_Location_data location(const uint8_t *wire) {
  ODID_Location_data out;
  assert(decodeLocationMessage(&out, reinterpret_cast<const ODID_Location_encoded *>(wire))==ODID_SUCCESS);
  return out;
}
static void near(double actual, double expected, double tolerance) { assert(fabs(actual-expected)<=tolerance); }
static void accuracy(const ODID_Location_data &p, bool synced=true) {
  assert(p.HorizAccuracy==ODID_HOR_ACC_10_METER);
  assert(p.VertAccuracy==ODID_VER_ACC_3_METER);
  assert(p.SpeedAccuracy==ODID_SPEED_ACC_1_METERS_PER_SECOND);
  assert(p.TSAccuracy==(synced?ODID_TIME_ACC_0_1_SECOND:ODID_TIME_ACC_UNKNOWN));
  assert(p.HeightType==ODID_HEIGHT_REF_OVER_TAKEOFF);
}
static void timeTests() {
  lab::BroadcastClock clock;
  assert(!clock.at(100).valid());
  assert(!clock.sync(lab::BroadcastClock::MinUnixMs-1,10));
  assert(!clock.sync(lab::BroadcastClock::MaxUnixMs,10));
  constexpr uint64_t hour=1793725200000ULL;
  static_assert(hour%3600000==0,"fixture on UTC hour boundary");
  assert(clock.sync(hour+3599999,0xfffffff0u));
  near(clock.at(0xfffffff0u).seconds,3599.9,0.001);
  auto t=clock.at(0x54u); // 100 ms across millis() wrap
  assert(t.valid());near(t.seconds,0,0.001);
  assert(t.since2019==(hour+3600000)/1000-1546300800ULL);
  assert(!clock.at(uint32_t(0xfffffff0u+86400001u)).valid());
  assert(clock.sync(hour+123456,400));
  assert(!clock.sync(0,500)); // rejected sync preserves last valid anchor
  near(clock.at(500).seconds,123.5,0.001);
  std::puts("PASS clock: UTC hour rollover, millis rollover, expiry, invalid sync");
}
static void configTests() {
  static_assert(std::is_trivially_copyable<lab::Config>::value,"NVS payload must be trivially copyable");
  lab::ConfigV2 old;strcpy(old.uasId,"TEST-SAVED-ID");strcpy(old.operatorId,"TEST-SAVED-OP");
  old.lat=37.25;old.lon=112.5;old.altitude=3586.5;old.opAltitude=3500;old.duration=120;
  lab::Config next;assert(lab::restoreConfig(&old,sizeof(old),next));
  assert(next.version==3 && !strcmp(next.uasId,old.uasId) && !strcmp(next.operatorId,old.operatorId));
  assert(next.lat==old.lat && next.lon==old.lon && next.altitude==old.altitude && next.opAltitude==old.opAltitude && next.duration==old.duration);
  assert(next.height==30 && next.speed==0 && next.verticalSpeed==0 && next.heading==0);
  next.height=120;next.speed=15.25;next.heading=270;next.verticalSpeed=-1.5;
  lab::Config restored;assert(lab::restoreConfig(&next,sizeof(next),restored));
  assert(restored.height==120 && restored.speed==15.25 && restored.heading==270 && restored.verticalSpeed==-1.5);
  auto unchanged=restored;next.speed=INFINITY;
  assert(!lab::restoreConfig(&next,sizeof(next),restored));assert(restored.speed==unchanged.speed);
  assert(!lab::restoreConfig(&old,sizeof(old)-1,restored));old.version=99;assert(!lab::restoreConfig(&old,sizeof(old),restored));
  for(auto field:{&lab::Config::height,&lab::Config::speed,&lab::Config::verticalSpeed,&lab::Config::heading}){
    lab::Config c;c.*field=NAN;assert(!lab::valid(c));c.*field=INFINITY;assert(!lab::valid(c));
  }
  lab::Config c;c.height=-1000;assert(!lab::valid(c));c={};c.speed=-0.25;assert(!lab::valid(c));c={};c.verticalSpeed=62.5;assert(!lab::valid(c));c={};c.heading=361;assert(!lab::valid(c));
  std::printf("PASS config: v2 migration and v3 round trip, invalid data; sizes %zu/%zu\n",sizeof(old),sizeof(next));
}
static void singleTests() {
  lab::Config c;c.lat=37.865271;c.lon=112.579663;c.altitude=3586.5;c.height=86.5;c.speed=15.25;c.verticalSpeed=-1.5;c.heading=270;
  const lab::TelemetryTime time{123.4f,247000123};lab::Messages m;assert(m.build(c,time));
  auto p=location(m.data[1]);accuracy(p);near(p.Latitude,c.lat,1e-7);near(p.Longitude,c.lon,1e-7);
  near(p.Height,86.5,0.001);near(p.AltitudeGeo,3586.5,0.001);near(p.Direction,270,0.001);near(p.SpeedHorizontal,15.25,0.001);near(p.SpeedVertical,-1.5,0.001);near(p.TimeStamp,123.4,0.001);
  assert(p.Status==ODID_STATUS_AIRBORNE);
  // Check the actual Location wire fields, including accuracy nibbles, independently.
  assert(m.data[1][19]==0x5A && m.data[1][20]==0x03 && m.data[1][23]==0x01);
  assert(m.data[1][21]==0xD2 && m.data[1][22]==0x04);
  uint8_t ble[31],wifi[110];m.ble(ble,1,17);m.wifi(wifi,18);
  assert(ble[0]==30 && ble[5]==17 && memcmp(ble+6,m.data[1],25)==0);
  assert(wifi[1]+2==sizeof(wifi) && wifi[7]==0xF2 && wifi[9]==4);
  ODID_UAS_Data decoded;odid_initUasData(&decoded);
  assert(decodeMessagePack(&decoded,reinterpret_cast<const ODID_MessagePack_encoded *>(wifi+7))==ODID_SUCCESS);
  assert(decoded.LocationValid && decoded.SystemValid && decoded.BasicIDValid[0] && decoded.OperatorIDValid);
  accuracy(decoded.Location);assert(decoded.System.Timestamp==time.since2019);
  assert(m.build(c));p=location(m.data[1]);accuracy(p,false);assert(p.TimeStamp==INV_TIMESTAMP);
  c.height=0;c.speed=0;c.verticalSpeed=0;c.heading=360;assert(m.build(c,time));p=location(m.data[1]);assert(p.Status==ODID_STATUS_GROUND && p.Direction==0 && p.SpeedHorizontal==0 && p.SpeedVertical==0 && p.Height==0);
  for(float speed:{0.f,63.75f,64.5f,254.25f}){c.speed=speed;assert(m.build(c,time));near(location(m.data[1]).SpeedHorizontal,speed,0.001);}
  for(float height:{-999.5f,31767.5f}){c.height=height;assert(m.build(c,time));near(location(m.data[1]).Height,height,0.001);}
  for(float vertical:{-62.f,62.f}){c.verticalSpeed=vertical;assert(m.build(c,time));near(location(m.data[1]).SpeedVertical,vertical,0.001);}
  c.lat=c.lon=0;assert(m.build(c,time));assert(location(m.data[1]).HorizAccuracy==ODID_HOR_ACC_UNKNOWN);
  std::puts("PASS single: eight requested telemetry fields encoded over BLE and Wi-Fi, stationary zeroes, boundary values");
}
static double haversineM(double lat1, double lon1, double lat2, double lon2) {
  constexpr double kRad = 3.14159265358979323846 / 180.0;
  double dLat = (lat2 - lat1) * kRad, dLon = (lon2 - lon1) * kRad;
  double a = sin(dLat / 2) * sin(dLat / 2) + cos(lat1 * kRad) * cos(lat2 * kRad) * sin(dLon / 2) * sin(dLon / 2);
  return 6378137.0 * 2.0 * atan2(sqrt(a), sqrt(fmax(0.0, 1.0 - a)));
}
static void fleetTests() {
  lab::BroadcastClock clock;assert(clock.sync(1793728799900ULL,0));
  unsigned packets=0;
  for(uint16_t count:{1,100})for(double centerLat:{31.23,85.0,-85.0}) {
    lab::SimConfig c;c.count=count;c.centerLat=centerLat;c.centerLon=179.99;c.seed=12345;
    for(uint32_t elapsed:{0u,100u,17000u,599999u}) {
      std::set<std::string> ids;
      for(uint16_t i=0;i<count;++i){
        lab::SimDevice d;assert(lab::simulatedDevice(c,i,elapsed,d));assert(ids.insert(d.flight.uasId).second);
        const auto expectStatus=(d.flight.height==0 && d.verticalSpeed==0)?ODID_STATUS_GROUND:ODID_STATUS_AIRBORNE;
        for(bool takeoff:{false,true}){
          lab::SimMessages m;assert(m.build(d,takeoff,clock.at(elapsed)));
          uint8_t ble[lab::SimMessages::AdSize],wifi[lab::SimMessages::IeSize];m.ble(ble,5);m.wifi(wifi,6);
          for(const uint8_t *pack:{ble+6,wifi+7}){
            ODID_UAS_Data decoded;odid_initUasData(&decoded);assert(decodeMessagePack(&decoded,reinterpret_cast<const ODID_MessagePack_encoded *>(pack))==ODID_SUCCESS);
            assert(decoded.LocationValid && decoded.SystemValid && decoded.SelfIDValid);
            const auto &p=decoded.Location;accuracy(p);assert(p.Status==expectStatus);
            near(p.Height,d.flight.altitude-d.takeoffAltitude,0.251);near(p.AltitudeGeo,d.flight.altitude,0.251);
            near(p.SpeedHorizontal,d.speed,0.126);near(p.SpeedVertical,d.verticalSpeed,0.251);
            double angle=fabs(p.Direction-d.heading);assert(fmin(angle,360-angle)<=0.501);
            near(p.TimeStamp,clock.at(elapsed).seconds,0.001);
            assert(decoded.System.Timestamp==clock.at(elapsed).since2019);
            assert(decoded.System.OperatorLocationType==(takeoff?ODID_OPERATOR_LOCATION_TYPE_TAKEOFF:ODID_OPERATOR_LOCATION_TYPE_FIXED));
            near(decoded.System.OperatorLatitude,takeoff?d.takeoffLat:d.flight.opLat,1e-7);
            assert(strncmp(decoded.SelfID.Desc,"SIM|",4)==0);++packets;
          }
        }
      }
    }
  }
  std::printf("PASS fleet: %u decoded BLE/Wi-Fi packets, 1/100 devices, poles/dateline, takeoff/operator, ground/airborne status\n",packets);
}
static void realismTests() {
  lab::SimConfig c;c.count=100;c.duration=120;c.centerLat=31.23;c.centerLon=121.47;c.seed=0x2250CAFEu;
  for(uint16_t n:{1,10,20,50,100})assert(lab::validSimCount(n));
  assert(!lab::validSimCount(0) && !lab::validSimCount(2) && !lab::validSimCount(101));
  double minOpDist=1e9, maxOpDist=0, maxSpdErr=0, maxVzErr=0;
  int seenPhase[7]{};
  int diagClimbCount=0;
  assert(lab::simActiveCount(c,0)==1 && lab::simActiveCount(c,5000)>40 && lab::simActiveCount(c,10000)==100);
  for(uint16_t i=0;i<c.count;++i){
    lab::SimDevice d0;assert(lab::simulatedDevice(c,i,0,d0));
    assert(d0.phase==lab::SimPhase::Ground && d0.flight.height==0 && d0.speed==0 && d0.verticalSpeed==0);
    near(d0.flight.lat,d0.takeoffLat,1e-9);near(d0.flight.lon,d0.takeoffLon,1e-9);
    const double opDist=haversineM(d0.flight.opLat,d0.flight.opLon,d0.takeoffLat,d0.takeoffLon);
    assert(opDist>=1.0 && opDist<=5.0);
    if(opDist<minOpDist)minOpDist=opDist;
    if(opDist>maxOpDist)maxOpDist=opDist;
    // Constant-acceleration liftoff right after arming (onlineMs): h(1s) ~= 4 * h(0.5s), never teleporting.
    lab::SimDevice arm0, arm05, arm10, arm50;
    assert(lab::simulatedDevice(c,i,d0.onlineMs,arm0));
    assert(lab::simulatedDevice(c,i,d0.onlineMs+500,arm05));
    assert(lab::simulatedDevice(c,i,d0.onlineMs+1000,arm10));
    assert(lab::simulatedDevice(c,i,d0.onlineMs+5000,arm50));
    assert(arm0.flight.height==0.0f && arm0.speed==0.0f && arm0.verticalSpeed==0.0f);
    assert(arm05.phase==lab::SimPhase::Takeoff && arm05.flight.height>0.05f && arm05.flight.height<1.5f && arm05.verticalSpeed>0.3f);
    near(arm10.flight.height, arm05.flight.height*4.0, 0.02);
    near(arm10.verticalSpeed, arm05.verticalSpeed*2.0, 0.02);
    // Diagonal climb-out: at +5s after arming, climbing AND flying outward simultaneously.
    if(arm50.verticalSpeed>0.5f && arm50.speed>1.5f)++diagClimbCount;
    lab::SimDevice prev=d0;
    for(uint32_t sec=1;sec<=c.duration;++sec){
      lab::SimDevice cur, next200;
      assert(lab::simulatedDevice(c,i,sec*1000u,cur));
      assert(lab::simulatedDevice(c,i,sec*1000u+200u,next200));
      seenPhase[int(cur.phase)]++;
      assert(cur.flight.height>=0.0f && cur.flight.height<=125.0f);
      assert(cur.speed>=0.0f && cur.speed<=18.0f);
      assert(cur.verticalSpeed>=-6.0f && cur.verticalSpeed<=7.0f);
      if(cur.phase==lab::SimPhase::Hover){ assert(cur.speed==0.0f && cur.verticalSpeed==0.0f && cur.flight.height>=19.9f); }
      if(cur.phase==lab::SimPhase::Ground || cur.phase==lab::SimPhase::Landed){ assert(cur.flight.height==0.0f && cur.speed==0.0f && cur.verticalSpeed==0.0f); }
      // Numerical GPS speed vs reported RID speed must match closely (no frozen GPS while reporting 8 m/s).
      const double vNum=haversineM(cur.flight.lat,cur.flight.lon,next200.flight.lat,next200.flight.lon)/0.2;
      const double vzNum=(next200.flight.height-cur.flight.height)/0.2;
      const double spdErr=fabs(vNum-0.5*(cur.speed+next200.speed));
      const double vzErr=fabs(vzNum-0.5*(cur.verticalSpeed+next200.verticalSpeed));
      if(spdErr>maxSpdErr)maxSpdErr=spdErr;
      if(vzErr>maxVzErr)maxVzErr=vzErr;
      // Continuous motion check: no teleportation between consecutive 1-second samples.
      const double stepM=haversineM(prev.flight.lat,prev.flight.lon,cur.flight.lat,cur.flight.lon);
      assert(stepM<=20.0);
      assert(fabs(cur.flight.height-prev.flight.height)<=7.5f);
      // Always strictly inside the 10 km circle.
      assert(haversineM(c.centerLat,c.centerLon,cur.flight.lat,cur.flight.lon)<=10000.0);
      prev=cur;
    }
  }
  assert(minOpDist>=1.0 && maxOpDist<=5.0 && (maxOpDist-minOpDist)>=2.0);
  assert(diagClimbCount>=95);
  assert(maxSpdErr<=0.15 && maxVzErr<=0.15);
  for(int p=0;p<7;++p)assert(seenPhase[p]>0);
  std::printf("PASS realism: op-takeoff=%.2f..%.2fm, diagClimb=%d/100, maxSpdErr=%.3fm/s, maxVzErr=%.3fm/s, phases G=%d TO=%d CR=%d HV=%d RT=%d LD=%d DN=%d\n",
    minOpDist,maxOpDist,diagClimbCount,maxSpdErr,maxVzErr,
    seenPhase[0],seenPhase[1],seenPhase[2],seenPhase[3],seenPhase[4],seenPhase[5],seenPhase[6]);
}
int main(){timeTests();configTests();singleTests();fleetTests();realismTests();}
