#include "tx_codec.h"
#include "simulation.h"
#include "rid_decoder.h"
#include "rx_transport.h"
#include "model_catalog.h"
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
  for(uint16_t count:{1,100,200})for(double centerLat:{31.23,85.0,-85.0}) {
    lab::SimConfig c;c.count=count;c.centerLat=centerLat;c.centerLon=179.99;c.seed=12345;
    for(uint32_t elapsed:{0u,100u,17000u,599999u}) {
      std::set<std::string> ids, wifiMacs, bleMacs;
      for(uint16_t i=0;i<count;++i){
        lab::SimDevice d;assert(lab::simulatedDevice(c,i,elapsed,d));assert(ids.insert(d.flight.uasId).second);
        assert(wifiMacs.insert(std::string(reinterpret_cast<const char *>(d.wifiMac),6)).second);
        assert(bleMacs.insert(std::string(reinterpret_cast<const char *>(d.bleMac),6)).second);
        const auto expectStatus=(d.flight.height==0 && d.verticalSpeed==0)?ODID_STATUS_GROUND:ODID_STATUS_AIRBORNE;
        for(bool takeoff:{false,true}){
          lab::SimMessages m;assert(m.build(d,takeoff,clock.at(elapsed)));
          uint8_t ble[lab::SimMessages::AdSize],wifi[lab::SimMessages::IeSize];m.ble(ble,5);m.wifi(wifi,6);
          for(const uint8_t *pack:{ble+6,wifi+7}){
            ODID_UAS_Data decoded;odid_initUasData(&decoded);assert(decodeMessagePack(&decoded,reinterpret_cast<const ODID_MessagePack_encoded *>(pack))==ODID_SUCCESS);
            assert(decoded.LocationValid && decoded.SystemValid && decoded.SelfIDValid);
            const auto &p=decoded.Location;
            assert(p.HorizAccuracy>=ODID_HOR_ACC_30_METER && p.HorizAccuracy<=ODID_HOR_ACC_1_METER);
            assert(p.VertAccuracy>=ODID_VER_ACC_10_METER && p.VertAccuracy<=ODID_VER_ACC_1_METER);
            assert(p.BaroAccuracy==ODID_VER_ACC_10_METER || p.BaroAccuracy==ODID_VER_ACC_3_METER);
            assert(p.SpeedAccuracy>=ODID_SPEED_ACC_3_METERS_PER_SECOND && p.SpeedAccuracy<=ODID_SPEED_ACC_0_3_METERS_PER_SECOND);
            assert(p.TSAccuracy>=ODID_TIME_ACC_0_1_SECOND && p.TSAccuracy<=ODID_TIME_ACC_0_3_SECOND);
            assert(p.HeightType==ODID_HEIGHT_REF_OVER_TAKEOFF);
            assert(p.Status==expectStatus);
            near(p.Height,d.flight.altitude-d.takeoffAltitude,0.251);near(p.AltitudeGeo,d.flight.altitude,0.251);
            near(p.AltitudeBaro,d.pressureAltitude,0.251);
            near(p.SpeedHorizontal,d.speed,0.126);near(p.SpeedVertical,d.verticalSpeed,0.251);
            double angle=fabs(p.Direction-d.heading);assert(fmin(angle,360-angle)<=0.501);
            near(p.TimeStamp,clock.at(elapsed).seconds,0.001);
            assert(decoded.System.Timestamp==clock.at(elapsed).since2019);
            assert(decoded.System.OperatorLocationType==(takeoff?ODID_OPERATOR_LOCATION_TYPE_TAKEOFF:ODID_OPERATOR_LOCATION_TYPE_LIVE_GNSS));
            near(decoded.System.OperatorLatitude,takeoff?d.takeoffLat:d.flight.opLat,1e-7);
            assert(strncmp(decoded.SelfID.Desc,"SIM|",4)==0);++packets;
          }
        }
      }
    }
  }
  std::printf("PASS fleet: %u decoded BLE/Wi-Fi packets, 1/100/200 devices, poles/dateline, takeoff/operator, ground/airborne status\n",packets);
}
static void realismTests() {
  for(uint16_t n:{1,10,20,50,100,200})assert(lab::validSimCount(n));
  assert(!lab::validSimCount(0) && !lab::validSimCount(2) && !lab::validSimCount(101) && !lab::validSimCount(201));
  for(uint32_t r:{100u,250u,500u,1000u,3500u,10000u,20000u,30000u,50000u})assert(lab::validSimRadius(r));
  assert(!lab::validSimRadius(0) && !lab::validSimRadius(99) && !lab::validSimRadius(50001));

  // Verify no Autel consumer models in SimModels, while receive-side catalog still recognizes Autel 1748F SNs!
  for(auto name:lab::SimModels){
    assert(strcmp(name,"evolite")!=0 && strcmp(name,"evoiipro")!=0);
    assert(lab::simModelPrefix(name)!=nullptr);
  }
  rid::Device autelRx{};autelRx.idType=1;strcpy(autelRx.uasId,"1748FEV5LTE123456789");
  const auto *autelMatch=rid::serialModel(autelRx);
  assert(autelMatch && strcmp(autelMatch->model,"evolite")==0);

  // Exact SouSouFly (com.arcgine.safesky) verified mainland prefixes: every simulated drone must match!
  const std::set<std::string> sousouPrefixes={
    "1581F9DE","1581F8LQ","1581F895","1581F7V2","1581F87L",
    "1581F6Z9","1581F8PJ","1581F5YH","1581F6N8","1581F3YT",
    "1581F3N3","1581F6W8","1581F67Q","1581F67P","1581F45T",
    "1581F4Z4","1581F7K3","1581F5BK","1581F5FH","2137FDE1"
  };
  lab::SimConfig c200;c200.count=200;c200.seed=0x2280BEEFu;
  for(uint16_t i=0;i<200;++i){
    lab::SimDevice d;assert(lab::simulatedDevice(c200,i,5000,d));
    assert(strlen(d.flight.uasId)==20);
    assert(sousouPrefixes.count(std::string(d.flight.uasId,8))==1);
    rid::Device rx{};rx.idType=1;strcpy(rx.uasId,d.flight.uasId);
    assert(rid::serialModel(rx)!=nullptr);
  }

  // Verify custom radii (100 m micro-field up to 50 km region) obey both area radius and +-10 km from controller.
  for(uint32_t r:{100u,250u,3500u,20000u,50000u}){
    lab::SimConfig rc;rc.count=50;rc.radiusM=r;rc.duration=60;rc.seed=0x22601234u;
    for(uint16_t i=0;i<rc.count;++i)for(uint32_t sec:{0u,15u,30u,45u,58u}){
      lab::SimDevice d;assert(lab::simulatedDevice(rc,i,sec*1000u,d));
      assert(haversineM(rc.centerLat,rc.centerLon,d.flight.lat,d.flight.lon)<=double(r)+1.5);
      assert(haversineM(d.flight.opLat,d.flight.opLon,d.flight.lat,d.flight.lon)<=10000.0);
    }
  }

  lab::SimConfig c;c.count=100;c.duration=120;c.radiusM=10000;c.centerLat=31.23;c.centerLon=121.47;c.seed=0x2260CAFEu;
  double minOpDist=1e9, maxOpDist=0, minLandDist=1e9, maxLandDist=0, maxSpdErr=0, maxVzErr=0;
  int seenPhase[8]{};
  int diagClimbCount=0, poweredOffCount=0;
  std::set<std::string> opIds, snIds;
  assert(lab::simActiveCount(c,0)==1 && lab::simActiveCount(c,5000)>40 && lab::simActiveCount(c,10000)==100);
  for(uint16_t i=0;i<c.count;++i){
    lab::SimDevice d0;assert(lab::simulatedDevice(c,i,0,d0));
    assert(d0.phase==lab::SimPhase::Ground && d0.flight.height==0 && d0.speed==0 && d0.verticalSpeed==0);
    near(d0.flight.lat,d0.takeoffLat,1e-9);near(d0.flight.lon,d0.takeoffLon,1e-9);
    // Realistic non-sequential Operator ID (16-char uppercase alnum starting with CHN/UAS, no SIM-OP-).
    assert(strlen(d0.flight.operatorId)==16);
    assert(strncmp(d0.flight.operatorId,"CHN",3)==0 || strncmp(d0.flight.operatorId,"UAS",3)==0);
    assert(strncmp(d0.flight.operatorId,"SIM-OP",6)!=0);
    for(const char *p=d0.flight.operatorId;*p;++p)assert((*p>='0'&&*p<='9')||(*p>='A'&&*p<='Z'));
    assert(opIds.insert(d0.flight.operatorId).second);
    assert(snIds.insert(d0.flight.uasId).second);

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
    if(arm50.verticalSpeed>0.5f && arm50.speed>1.0f)++diagClimbCount;

    lab::SimDevice prev=d0;
    bool sawOff=false;
    for(uint32_t sec=1;sec<=c.duration;++sec){
      lab::SimDevice cur, next200;
      assert(lab::simulatedDevice(c,i,sec*1000u,cur));
      assert(lab::simulatedDevice(c,i,sec*1000u+200u,next200));
      seenPhase[int(cur.phase)]++;
      assert(cur.flight.height>=0.0f && cur.flight.height<=125.0f);
      assert(cur.speed>=0.0f && cur.speed<=20.0f);
      assert(cur.verticalSpeed>=-7.0f && cur.verticalSpeed<=7.5f);
      if(cur.phase==lab::SimPhase::Hover){ assert(cur.speed<=1.8f && fabs(cur.verticalSpeed)<=0.8f && cur.flight.height>=12.0f); }
      if(cur.phase==lab::SimPhase::Ground || cur.phase==lab::SimPhase::Landed || cur.phase==lab::SimPhase::Off){
        assert(cur.flight.height==0.0f && cur.speed==0.0f && cur.verticalSpeed==0.0f);
      }
      if(cur.phase==lab::SimPhase::Off){
        assert(!cur.broadcasting);
        if(!sawOff){
          sawOff=true;++poweredOffCount;
          const double ld=haversineM(cur.takeoffLat,cur.takeoffLon,cur.flight.lat,cur.flight.lon);
          assert(ld>=1.5 && ld<=20.0);
          if(ld<minLandDist)minLandDist=ld;
          if(ld>maxLandDist)maxLandDist=ld;
        }
      }
      const double vNum=haversineM(cur.flight.lat,cur.flight.lon,next200.flight.lat,next200.flight.lon)/0.2;
      const double vzNum=(next200.flight.height-cur.flight.height)/0.2;
      const double spdErr=fabs(vNum-0.5*(cur.speed+next200.speed));
      const double vzErr=fabs(vzNum-0.5*(cur.verticalSpeed+next200.verticalSpeed));
      if(spdErr>maxSpdErr)maxSpdErr=spdErr;
      if(vzErr>maxVzErr)maxVzErr=vzErr;
      const double stepM=haversineM(prev.flight.lat,prev.flight.lon,cur.flight.lat,cur.flight.lon);
      assert(stepM<=20.0);
      assert(fabs(cur.flight.height-prev.flight.height)<=7.5f);
      assert(haversineM(c.centerLat,c.centerLon,cur.flight.lat,cur.flight.lon)<=double(c.radiusM)+1.0);
      assert(haversineM(cur.flight.opLat,cur.flight.opLon,cur.flight.lat,cur.flight.lon)<=10000.0);
      prev=cur;
    }
  }
  assert(minOpDist>=1.0 && maxOpDist<=5.0 && (maxOpDist-minOpDist)>=2.0);
  assert(poweredOffCount>=90 && minLandDist>=1.5 && maxLandDist<=20.0);
  assert(diagClimbCount>=95);
  assert(maxSpdErr<=0.15 && maxVzErr<=0.15);
  for(int p=0;p<8;++p)assert(seenPhase[p]>0);
  std::printf("PASS realism: op-to=%.2f..%.2fm, land-to=%.2f..%.2fm, off=%d/100, diagClimb=%d/100, maxSpdErr=%.3f, maxVzErr=%.3f, phases G=%d TO=%d CR=%d HV=%d RT=%d LD=%d DN=%d OFF=%d\n",
    minOpDist,maxOpDist,minLandDist,maxLandDist,poweredOffCount,diagClimbCount,maxSpdErr,maxVzErr,
    seenPhase[0],seenPhase[1],seenPhase[2],seenPhase[3],seenPhase[4],seenPhase[5],seenPhase[6],seenPhase[7]);
}
static void putU16(uint8_t *p, uint16_t v) { p[0] = uint8_t(v & 0xFF); p[1] = uint8_t(v >> 8); }
static void putI16(uint8_t *p, int16_t v) { putU16(p, uint16_t(v)); }
static void putI32(uint8_t *p, int32_t v) {
  uint32_t u = uint32_t(v);
  p[0] = uint8_t(u & 0xFF); p[1] = uint8_t((u >> 8) & 0xFF);
  p[2] = uint8_t((u >> 16) & 0xFF); p[3] = uint8_t((u >> 24) & 0xFF);
}
static void rxMergeAndDjiTests() {
  rid::Table t;
  // 1) Dual-transport ASTM Wi-Fi + BLE with DIFFERENT MACs must merge into 1 aircraft ("Wi-Fi + BLE")
  lab::Config cfg;
  strcpy(cfg.uasId, "1581F9DE24A7K3M9Q1B0");
  strcpy(cfg.operatorId, "CHN8K4M29P7X3Q1A");
  cfg.lat = 31.234567; cfg.lon = 121.471234; cfg.altitude = 92.5f;
  cfg.opLat = 31.231000; cfg.opLon = 121.470100; cfg.opAltitude = 12.0f;
  cfg.height = 80.5f; cfg.speed = 9.5f; cfg.heading = 135.0f; cfg.verticalSpeed = 1.5f;
  lab::Messages m;
  assert(m.build(cfg));

  uint8_t wifiIe[110]{}; m.wifi(wifiIe, 1);
  const uint8_t wifiMac[6] = {0xAA, 0xBB, 0xCC, 0x01, 0x02, 0x03};
  const uint8_t bleMac[6]  = {0xDE, 0xAD, 0xBE, 0x04, 0x05, 0x06};

  // Out-of-order BLE Location-only arrives first (no UAS ID yet) -> orphan slot
  rid::Frame fBleLoc{};
  memcpy(fBleLoc.mac, bleMac, 6); fBleLoc.source = 0; fBleLoc.protocol = 0; fBleLoc.transport = 1;
  fBleLoc.phy = 3; fBleLoc.rssi = -72; fBleLoc.received = 1000; fBleLoc.length = 25;
  memcpy(fBleLoc.payload, m.data[1], 25);
  assert(t.accept(fBleLoc));
  assert(t.count == 1 && t.devices[0].sourceMask == 1);

  // Wi-Fi Message Pack arrives with full SN + Operator + Location -> temporarily 2nd slot
  rid::Frame fWifi{};
  memcpy(fWifi.mac, wifiMac, 6); fWifi.source = 1; fWifi.protocol = 0; fWifi.transport = 2;
  fWifi.channel = 6; fWifi.rssi = -58; fWifi.received = 1500; fWifi.length = uint16_t(wifiIe[1] - 5);
  memcpy(fWifi.payload, wifiIe + 7, fWifi.length);
  assert(t.accept(fWifi));
  assert(t.count == 2);

  // BLE Basic ID arrives on bleMac -> must coalesce orphan BLE slot + Wi-Fi slot into ONE Wi-Fi + BLE aircraft!
  rid::Frame fBleId{};
  memcpy(fBleId.mac, bleMac, 6); fBleId.source = 0; fBleId.protocol = 0; fBleId.transport = 1;
  fBleId.phy = 3; fBleId.rssi = -64; fBleId.received = 2000; fBleId.length = 25;
  memcpy(fBleId.payload, m.data[0], 25);
  assert(t.accept(fBleId));
  assert(t.count == 1);
  assert(t.devices[0].sourceMask == 3); // Wi-Fi + BLE
  assert(t.devices[0].wifiPackets == 1 && t.devices[0].blePackets == 2 && t.devices[0].packets == 3);
  assert(t.devices[0].rssi == -58 && t.devices[0].wifiRssi == -58 && t.devices[0].bleRssi == -64);
  assert(t.devices[0].wifiChannel == 6 && t.devices[0].blePhy == 3);
  assert(strcmp(t.devices[0].uasId, "1581F9DE24A7K3M9Q1B0") == 0);
  assert(t.devices[0].operatorPosition.valid);

  // 2) DJI proprietary Wi-Fi DroneID v2 Beacon frame with independent Return-to-Home (Home) point
  uint8_t beacon[140]{};
  beacon[0] = 0x80; // Beacon
  memcpy(beacon + 10, wifiMac, 6);
  size_t pos = 36;
  beacon[pos++] = 221; // Vendor Specific IE
  uint8_t rec[70]{};
  rec[0] = 2; // version 2
  putU16(rec + 1, 42);
  putU16(rec + 3, 0x03E5); // serial + home + air + gps + alt + height valid
  memcpy(rec + 5, "1581F9DE24A7K3M9", 16);
  const double dLat = 31.2350, dLon = 121.4720;
  const double aLat = 31.2312, aLon = 121.4702;
  const double hLat = 31.2315, hLon = 121.4705;
  putI32(rec + 21, int32_t(llround(dLon * rid::DjiRadScale)));
  putI32(rec + 25, int32_t(llround(dLat * rid::DjiRadScale)));
  putI16(rec + 29, 650);  // height 65.0 m
  putI16(rec + 31, 820);  // alt 82.0 m
  putI16(rec + 33, 600);  // vn 6 m/s
  putI16(rec + 35, 800);  // ve 8 m/s => speed 10 m/s
  putI16(rec + 37, 150);  // vu 1.5 m/s
  putI16(rec + 39, 9000); // yaw 90 deg
  putI32(rec + 49, int32_t(llround(aLat * rid::DjiRadScale)));
  putI32(rec + 53, int32_t(llround(aLon * rid::DjiRadScale)));
  putI32(rec + 57, int32_t(llround(hLon * rid::DjiRadScale)));
  putI32(rec + 61, int32_t(llround(hLat * rid::DjiRadScale)));
  rec[65] = 68;
  beacon[pos++] = uint8_t(7 + sizeof(rec));
  beacon[pos++] = 0x26; beacon[pos++] = 0x37; beacon[pos++] = 0x12; // DJI OUI
  beacon[pos++] = 0x58; beacon[pos++] = 0x62; beacon[pos++] = 0x13; beacon[pos++] = 0x10;
  memcpy(beacon + pos, rec, sizeof(rec));
  pos += sizeof(rec);

  int emitted = 0;
  rid::wifiFrame(beacon, pos, [&](const uint8_t *p, size_t len, uint8_t proto, uint8_t transport) {
    ++emitted;
    assert(proto == 2 && transport == 4);
    rid::Frame fd{};
    memcpy(fd.mac, wifiMac, 6); fd.source = 1; fd.protocol = proto; fd.transport = transport;
    fd.channel = 6; fd.rssi = -52; fd.received = 2500; fd.length = uint16_t(len);
    memcpy(fd.payload, p, len);
    assert(t.accept(fd));
  });
  assert(emitted == 1);
  // Separate 16-char DJI SN creates a DJI entry with valid drone + operator + home coordinates
  bool foundDji = false;
  for (size_t i = 0; i < t.count; ++i) {
    if (strcmp(t.devices[i].uasId, "1581F9DE24A7K3M9") == 0) {
      foundDji = true;
      assert(t.devices[i].hasLocation && t.devices[i].operatorPosition.valid && t.devices[i].homePosition.valid);
      near(t.devices[i].lat, dLat, 1e-4); near(t.devices[i].lon, dLon, 1e-4);
      near(t.devices[i].operatorPosition.lat, aLat, 1e-4); near(t.devices[i].operatorPosition.lon, aLon, 1e-4);
      near(t.devices[i].homePosition.lat, hLat, 1e-4); near(t.devices[i].homePosition.lon, hLon, 1e-4);
      near(t.devices[i].speed, 10.0, 0.05); near(t.devices[i].heading, 90.0, 0.1);
    }
  }
  assert(foundDji);

  // 3) Per-channel expiry: Wi-Fi expires after 60s while BLE stays active -> sourceMask drops 3 -> 1
  fBleId.received = 61600;
  assert(t.accept(fBleId));
  t.expire(61600);
  bool foundMerged = false;
  for (size_t i = 0; i < t.count; ++i) {
    if (strcmp(t.devices[i].uasId, "1581F9DE24A7K3M9Q1B0") == 0) {
      foundMerged = true;
      assert(t.devices[i].sourceMask == 1 && t.devices[i].rssi == -64);
    }
  }
  assert(foundMerged);
  std::puts("PASS rx_merge_dji: Wi-Fi+BLE dedup, orphan coalescing, channel expiry, and DJI DroneID v2 home point");
}
static void protocolDepthTests() {
  lab::BroadcastClock clock;
  assert(clock.sync(1793725200000ULL, 1000)); // 2026-11-03T17:00:00.000Z
  const auto tNow = clock.at(12500);
  assert(tNow.valid() && tNow.unixMs == 1793725211500ULL);

  // 1) Multi-standard TX (Astm 0xF2, Gb42590 0xF1, Gb46750 0xFF, Dual) round-tripped through rx_transport + rid::Table
  lab::SimConfig sc; sc.count = 1; sc.seed = 0x22901234u;
  lab::SimDevice sd; assert(lab::simulatedDevice(sc, 0, 15000, sd));

  // 1a) GB 42590-2023 (0xF1) via Wi-Fi Beacon
  {
    lab::SimMessages sm; assert(sm.build(sd, false, tNow, lab::TxStandard::Gb42590));
    uint8_t beacon[256]{};
    const size_t n = lab::simulatedBeacon(beacon, sizeof(beacon), sd, sm, 10, 15000, 6);
    assert(n > 60);
    rid::Table tab;
    int cnt = 0;
    rid::wifiFrame(beacon, n, [&](const uint8_t *p, size_t len, uint8_t proto, uint8_t tr, const rid::FrameMeta &meta) {
      ++cnt;
      assert(proto == 0 && tr == 2 && meta.hasCounter && meta.counter == 10);
      assert(strcmp(meta.ssid, sd.beaconSsid) == 0);
      assert(meta.oui[0] == 0xFA && meta.oui[1] == 0x0B && meta.oui[2] == 0xBC);
      rid::Frame f{}; memcpy(f.mac, sd.wifiMac, 6); f.source = 1; f.protocol = proto; f.transport = tr;
      f.channel = 6; f.rssi = -55; f.received = 15000; f.length = uint16_t(len);
      f.hasCounter = meta.hasCounter; f.counter = meta.counter;
      memcpy(f.oui, meta.oui, 3); memcpy(f.ssid, meta.ssid, sizeof(f.ssid));
      memcpy(f.payload, p, len);
      assert(tab.accept(f));
    });
    assert(cnt == 1 && tab.count == 1);
    assert(tab.devices[0].astmVersionMask == 2u); // 0xF1 (GB 42590-2023)
    assert(strcmp(tab.devices[0].ssid, sd.beaconSsid) == 0);
    assert(tab.devices[0].lastRawLen == 64 && tab.devices[0].lastRawTotal == 128);
  }

  // 1b) Dual Standard (ASTM 0xF2 + GB 46750-2025 0xFF) via BLE 5 Extended Adv + Wi-Fi Beacon
  {
    lab::SimMessages sm; assert(sm.build(sd, false, tNow, lab::TxStandard::Dual));
    uint8_t bleAd[lab::SimMessages::MaxExtAdSize]{};
    const size_t adLen = sm.blePayload(bleAd, 7);
    assert(adLen > 180 && adLen <= lab::SimMessages::MaxExtAdSize);
    rid::Table tab;
    int bleEmits = 0;
    rid::advertising(bleAd, adLen, [&](const uint8_t *p, size_t len, uint8_t proto, const rid::FrameMeta &meta) {
      ++bleEmits;
      rid::Frame f{}; memcpy(f.mac, sd.bleMac, 6); f.source = 0; f.protocol = proto; f.transport = 1;
      f.phy = 1; f.rssi = -60; f.received = 20000; f.length = uint16_t(len);
      f.hasCounter = meta.hasCounter; f.counter = meta.counter;
      memcpy(f.oui, meta.oui, 3); memcpy(f.payload, p, len);
      assert(tab.accept(f));
    });
    assert(bleEmits == 2 && tab.count == 1); // Both ASTM 0xF2 and GB 46750 0xFF merged into 1 aircraft!
    assert((tab.devices[0].protocolMask & 3u) == 3u);
    assert((tab.devices[0].astmVersionMask & 4u) != 0); // 0xF2
    assert(tab.devices[0].cnPackets == 1 && tab.devices[0].cn.timestamp_ms == tNow.unixMs);
    assert(tab.devices[0].accuracyReceived && tab.devices[0].horizAcc >= 9 && tab.devices[0].horizAcc <= 12);
    assert(tab.devices[0].hasPressureAltitude && fabs(tab.devices[0].pressureAltitude - sd.pressureAltitude) < 0.6f);
    assert(tab.devices[0].gbFlags[0] == 0xFF); // 0xFF when op_category optional bit set

    // Also feed Wi-Fi GB 46750 beacon with counter=10, then counter=13 -> counterGaps == 2 (not affected by BLE counter=7!)
    uint8_t gbBeacon[256]{};
    for (uint8_t c : {uint8_t(10), uint8_t(13)}) {
      const size_t gn = lab::simulatedGbBeacon(gbBeacon, sizeof(gbBeacon), sd, sm, c, 21000, 6);
      assert(gn > 60);
      rid::wifiFrame(gbBeacon, gn, [&](const uint8_t *p, size_t len, uint8_t proto, uint8_t tr, const rid::FrameMeta &meta) {
        assert(proto == 1 && tr == 2 && meta.hasCounter && meta.counter == c);
        rid::Frame f{}; memcpy(f.mac, sd.wifiMac, 6); f.source = 1; f.protocol = proto; f.transport = tr;
        f.channel = 6; f.rssi = -52; f.received = 21000 + c * 100u; f.length = uint16_t(len);
        f.hasCounter = meta.hasCounter; f.counter = meta.counter;
        memcpy(f.oui, meta.oui, 3); memcpy(f.ssid, meta.ssid, sizeof(f.ssid));
        memcpy(f.payload, p, len);
        assert(tab.accept(f));
      });
    }
    assert(tab.count == 1 && tab.devices[0].sourceMask == 3u && tab.devices[0].counterGaps == 2u);
  }

  // 2) Dual-Slot Basic ID + Auth (Type 2) + Full System Area/Classification/OpAlt + AGL Height
  {
    rid::Table tab;
    const uint8_t mac[6] = {0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC};
    auto sendMsg = [&](const uint8_t msg[25], uint32_t ts, uint8_t cnt) {
      rid::Frame f{}; memcpy(f.mac, mac, 6); f.source = 0; f.protocol = 0; f.transport = 0;
      f.rssi = -62; f.received = ts; f.length = 25; f.hasCounter = true; f.counter = cnt;
      memcpy(f.payload, msg, 25);
      assert(tab.accept(f));
    };
    ODID_BasicID_data b1{}, b2{}; odid_initBasicIDData(&b1); odid_initBasicIDData(&b2);
    b1.IDType = ODID_IDTYPE_SERIAL_NUMBER; b1.UAType = ODID_UATYPE_HELICOPTER_OR_MULTIROTOR; strcpy(b1.UASID, "1581F9DE24A7K3M9Q1B0");
    b2.IDType = ODID_IDTYPE_CAA_REGISTRATION_ID; b2.UAType = ODID_UATYPE_HELICOPTER_OR_MULTIROTOR; strcpy(b2.UASID, "CAAC-2026-8899");
    uint8_t m1[25]{}, m2[25]{};
    assert(encodeBasicIDMessage(reinterpret_cast<ODID_BasicID_encoded *>(m1), &b1) == ODID_SUCCESS);
    assert(encodeBasicIDMessage(reinterpret_cast<ODID_BasicID_encoded *>(m2), &b2) == ODID_SUCCESS);
    sendMsg(m1, 1000, 1);
    sendMsg(m2, 1200, 1);
    assert(tab.count == 1);
    assert(strcmp(tab.devices[0].uasId, "1581F9DE24A7K3M9Q1B0") == 0 && tab.devices[0].idType == 1);
    assert(strcmp(tab.devices[0].secondaryId, "CAAC-2026-8899") == 0 && tab.devices[0].secondaryIdType == 2);

    ODID_Auth_data a0{}; odid_initAuthData(&a0);
    a0.DataPage = 0; a0.AuthType = ODID_AUTH_MESSAGE_SET_SIGNATURE; a0.LastPageIndex = 1; a0.Length = 32; a0.Timestamp = 247000500;
    for (int i = 0; i < 17; ++i) a0.AuthData[i] = uint8_t(0xA0 + i);
    uint8_t ma0[25]{}; assert(encodeAuthMessage(reinterpret_cast<ODID_Auth_encoded *>(ma0), &a0) == ODID_SUCCESS);
    sendMsg(ma0, 1400, 1);
    assert(tab.devices[0].authReceived && tab.devices[0].authPage0Received);
    assert(tab.devices[0].authType == 3 && tab.devices[0].authPageCount == 2 && tab.devices[0].authLength == 32);
    assert(tab.devices[0].authTimestamp == 247000500 && tab.devices[0].authPreview[0] == 0xA0);

    ODID_System_data sys{}; odid_initSystemData(&sys);
    sys.OperatorLocationType = ODID_OPERATOR_LOCATION_TYPE_LIVE_GNSS;
    sys.ClassificationType = ODID_CLASSIFICATION_TYPE_EU;
    sys.OperatorLatitude = 31.23; sys.OperatorLongitude = 121.47; sys.OperatorAltitudeGeo = 24.5f;
    sys.AreaCount = 5; sys.AreaRadius = 200; sys.AreaCeiling = 120.0f; sys.AreaFloor = 10.0f;
    sys.CategoryEU = ODID_CATEGORY_EU_SPECIFIC; sys.ClassEU = ODID_CLASS_EU_CLASS_2; sys.Timestamp = 247000555;
    uint8_t ms[25]{}; assert(encodeSystemMessage(reinterpret_cast<ODID_System_encoded *>(ms), &sys) == ODID_SUCCESS);
    sendMsg(ms, 1600, 1);
    assert(tab.devices[0].hasOperatorAltitude && fabs(tab.devices[0].operatorAltitude - 24.5f) < 0.6f);
    assert(tab.devices[0].areaCount == 5 && tab.devices[0].areaRadius == 200);
    assert(tab.devices[0].classificationType == 1 && tab.devices[0].categoryCode == 2 && tab.devices[0].classCode == 3);
    assert(tab.devices[0].hasSystemTimestamp && tab.devices[0].systemTimestamp == 247000555);
  }
  std::puts("PASS protocol_depth: F3411-22a/GB42590/GB46750/Dual TX+RX, dual Basic ID, Auth Type 2, System area/cls, counter gaps & raw HEX");
}
static void antiSpoofRealismTests() {
  // 1) Monotonic cross-hour clock & Location/System/GB46750 epoch coherence
  {
    lab::BroadcastClock clk;
    constexpr uint64_t hour = 1793725200000ULL; // exact UTC hour boundary
    assert(clk.sync(hour + 3599820ULL, 1000));
    uint64_t prevMs = 0;
    for (uint32_t dt : {0u, 100u, 200u, 300u, 1100u}) {
      const auto t = clk.at(1000 + dt);
      assert(t.valid() && t.unixMs >= prevMs);
      prevMs = t.unixMs;
      assert(uint32_t(floor(t.seconds)) == (t.since2019 % 3600u));
      assert(uint64_t(t.since2019) + 1546300800ULL == t.unixMs / 1000ULL);
    }
    // Small backward browser resync (<10 s) must be clamped so timestamps never regress
    assert(clk.sync(prevMs - 400ULL, 2200));
    assert(clk.at(2200).unixMs >= prevMs);
  }

  // 2) Dynamic accuracy variation, Baro-Geo physical consistency, non-zero C1 hover drift,
  //    live operator motion, 7-class model kinematics, and real DJI IEEE MAC OUIs
  lab::SimConfig cfg; cfg.count = 200; cfg.duration = 120; cfg.seed = 0x2300BEEFu;
  std::set<uint8_t> horizAccs, vertAccs, speedAccs, timeAccs;
  std::set<std::string> djiOuiSet = {"60:60:1F","34:D2:62","48:1C:B9","04:A8:5A","E4:7A:2C","58:B8:58","D0:B3:3F"};
  int hoverMovingCount = 0, walkingPilotCount = 0, hiddenSsidCount = 0, namedSsidCount = 0;
  double maxBaroRateErr = 0.0;
  double neoMaxSpd = 0.0, inspireMaxSpd = 0.0;

  for (uint16_t i = 0; i < cfg.count; ++i) {
    lab::SimDevice d0{}; assert(lab::simulatedDevice(cfg, i, 0, d0));
    char ouiStr[12];
    snprintf(ouiStr, sizeof(ouiStr), "%02X:%02X:%02X", d0.wifiMac[0], d0.wifiMac[1], d0.wifiMac[2]);
    assert((d0.wifiMac[0] & 1u) == 0); // unicast Wi-Fi MAC
    assert((d0.bleMac[0] & 0xC0u) == 0xC0u); // BLE static random address
    if (strncmp(d0.model, "antigravity", 11) != 0) assert(djiOuiSet.count(ouiStr) == 1);
    assert(strcmp(d0.beaconSsid, "RID-SIMULATED") != 0);
    if (!d0.beaconSsid[0]) ++hiddenSsidCount; else ++namedSsidCount;

    bool sawHoverMotion = false;
    double maxOpMove = 0.0, maxSpd = 0.0;
    for (uint32_t sec = 5; sec <= 105; sec += 5) {
      lab::SimDevice d1{}, d2{};
      assert(lab::simulatedDevice(cfg, i, sec * 1000u, d1));
      assert(lab::simulatedDevice(cfg, i, sec * 1000u + 200u, d2));
      horizAccs.insert(d1.accuracy.horiz);
      vertAccs.insert(d1.accuracy.vert);
      speedAccs.insert(d1.accuracy.speed);
      timeAccs.insert(d1.accuracy.time);
      if (d1.speed > maxSpd) maxSpd = d1.speed;
      if (d1.phase == lab::SimPhase::Hover && d1.speed > 0.05f) sawHoverMotion = true;
      const double opMove = haversineM(d0.flight.opLat, d0.flight.opLon, d1.flight.opLat, d1.flight.opLon);
      if (opMove > maxOpMove) maxOpMove = opMove;
      // Barometric altitude tracks vertical velocity closely with a steady local QNH offset
      assert(fabs(d1.pressureAltitude - d1.flight.altitude) <= 22.0f);
      if (d1.phase != lab::SimPhase::Ground && d1.phase != lab::SimPhase::Landed && d1.phase != lab::SimPhase::Off &&
          d2.phase == d1.phase) {
        const double baroVz = (d2.pressureAltitude - d1.pressureAltitude) / 0.2;
        const double err = fabs(baroVz - 0.5 * (d1.verticalSpeed + d2.verticalSpeed));
        if (err > maxBaroRateErr) maxBaroRateErr = err;
      }
    }
    if (sawHoverMotion) ++hoverMovingCount;
    if (maxOpMove >= 3.0) ++walkingPilotCount;
    if (!strcmp(d0.model, "neo") && maxSpd > neoMaxSpd) neoMaxSpd = maxSpd;
    if (!strcmp(d0.model, "inspire3") && maxSpd > inspireMaxSpd) inspireMaxSpd = maxSpd;
  }
  assert(horizAccs.size() >= 3 && vertAccs.size() >= 2 && speedAccs.size() >= 2 && timeAccs.size() >= 2);
  assert(hoverMovingCount >= 100);
  assert(walkingPilotCount >= 100);
  assert(hiddenSsidCount > 80 && namedSsidCount > 30);
  assert(maxBaroRateErr <= 0.15);
  assert(inspireMaxSpd > neoMaxSpd + 2.5);

  // 3) Per-aircraft continuous +1 Message Counter & RF timing jitter
  lab::SimCursor cur{};
  rid::Table tab;
  lab::SimDevice sd{}; assert(lab::simulatedDevice(cfg, 7, 15000, sd));
  for (int k = 0; k < 10; ++k) {
    lab::SimMessages sm; assert(sm.build(sd, false, lab::BroadcastClock::fromUnixMs(1793725200000ULL + k * 1000ULL)));
    uint8_t beacon[256]{};
    const uint8_t cnt = cur.nextCounter(7, false);
    assert(cnt == uint8_t(k));
    const size_t n = lab::simulatedBeacon(beacon, sizeof(beacon), sd, sm, cnt, 15000 + k * 1000u, 6);
    rid::wifiFrame(beacon, n, [&](const uint8_t *p, size_t len, uint8_t proto, uint8_t tr, const rid::FrameMeta &meta) {
      rid::Frame f{}; memcpy(f.mac, sd.wifiMac, 6); f.source = 1; f.protocol = proto; f.transport = tr;
      f.channel = 6; f.rssi = -55; f.received = 15000 + k * 1000u; f.length = uint16_t(len);
      f.hasCounter = meta.hasCounter; f.counter = meta.counter;
      memcpy(f.oui, meta.oui, 3); memcpy(f.ssid, meta.ssid, sizeof(f.ssid));
      memcpy(f.payload, p, len);
      assert(tab.accept(f));
    });
  }
  assert(tab.count == 1 && tab.devices[0].counterGaps == 0u && tab.devices[0].lastCounter == 9u);

  std::set<uint32_t> wifiSlots, bleSlots;
  for (uint32_t e = 0; e < 32; ++e) {
    wifiSlots.insert(lab::simJitteredSlotMs(cfg, false, 200, e));
    bleSlots.insert(lab::simJitteredSlotMs(cfg, true, 200, e));
  }
  assert(wifiSlots.size() >= 4 && bleSlots.size() >= 6);
  std::printf("PASS anti_spoof_realism: accH=%zu/%zu/%zu/%zu, hoverDrift=%d/200, walkPilots=%d/200, baroErr=%.3f, neo=%.1f<inspire=%.1fm/s, hiddenSSID=%d/%d\n",
    horizAccs.size(), vertAccs.size(), speedAccs.size(), timeAccs.size(),
    hoverMovingCount, walkingPilotCount, maxBaroRateErr, neoMaxSpd, inspireMaxSpd, hiddenSsidCount, namedSsidCount);
}
int main(){timeTests();configTests();singleTests();fleetTests();realismTests();rxMergeAndDjiTests();protocolDepthTests();antiSpoofRealismTests();}
