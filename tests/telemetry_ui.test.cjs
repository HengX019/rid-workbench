// Run with Playwright installed, or RID_PLAYWRIGHT_MODULE pointing to playwright-core.
const assert=require('node:assert/strict');
const fs=require('node:fs');
const path=require('node:path');
const {chromium}=require(process.env.RID_PLAYWRIGHT_MODULE||'playwright');
const root=path.join(__dirname,'../RID_Workbench');
const raw=(file,tag)=>fs.readFileSync(path.join(root,file),'utf8').split(`R"${tag}(`)[1].split(`)${tag}";`)[0];
const assets={'/':raw('page.h','HTML'),'/navigation.js':raw('navigation.h','JS'),'/map-picker.js':raw('map_picker.h','JS')};
const profile={horizontalAccuracyM:10,verticalAccuracyM:3,speedAccuracyMps:1,timeAccuracyS:0.1};
function fixture(){return {devices:1,packets:12,items:[{id:'1581F9DE24A7K3M9Q1B0',address:'AA:BB:CC:01:02:03',bleAddress:'DE:AD:BE:04:05:06',wifiAddress:'AA:BB:CC:01:02:03',source:'Wi-Fi + BLE',sourceMask:3,protocol:'ASTM F3411-22a (0xF2) + DJI DroneID v2',transport:'Wi-Fi Beacon + BLE 5',astmVersionMask:4,oui:'FA:0B:BC',ssid:'RID-SIMULATED',msgCounter:42,counterGaps:1,pktRateHz:2.5,rxChannel:6,wifiChannel:6,phy:3,blePhy:3,rssi:-56,wifiRssi:-56,bleRssi:-64,wifiPackets:7,blePackets:5,packets:12,age:1,locationAge:1,systemAge:2,coordSystem:'WGS-84',registration:'',uasId:'1581F9DE24A7K3M9Q1B0',idType:1,secondaryId:'CAAC-2026-8899',secondaryIdType:2,operatorIdType:0,model:'mini5pro',modelSource:'serial_catalog',modelCatalogVersion:'2026',modelCatalogPrefix:'1581F9DE',modelVariant:'',modelCatalogName:'mini5pro',modelCandidates:'',modelConflict:false,manufacturerCode:'',productModelCode:'',uaType:2,selfDescription:'',operatorId:'CHN8K4M29P7X3Q1A',messageMask:59,messageCounts:[4,4,1,0,2,2],locationReceived:true,systemReceived:true,type:15,lat:31.2350000,lon:121.4720000,alt:82.0,opLat:31.2312000,opLon:121.4702000,operatorAltitude:18.5,operatorAge:2,operatorCoordSystem:'WGS-84',takeoffLat:31.2314000,takeoffLon:121.4704000,takeoffAge:2,takeoffCoordSystem:'WGS-84',homeLat:31.2316000,homeLon:121.4706000,homeAge:2,homeCoordSystem:'WGS-84',speed:8.5,heading:90,verticalSpeed:0.5,relativeAltitude:65.0,heightRef:0,rawHeight:65.0,pressureAltitude:80.5,horizAcc:10,vertAcc:5,baroAcc:4,speedAcc:3,timeAcc:1,locTimestampS:123.4,systemTimestamp:247000555,areaCount:1,areaRadius:100,areaCeiling:120,areaFloor:0,classificationType:1,categoryCode:1,classCode:2,authReceived:true,authType:3,authPageCount:2,authPagesMask:1,authLength:32,authTimestamp:247000500,authHex:'A0A1A2A3A4A5A6A7',gbFlagsHex:'',djiVersion:2,djiStateHex:'03E5',lastRawTotal:128,lastRawHex:'F2190502123135383146394445',flightStatus:2}],monitoring:true,scanning:true,wifiListening:true,bleReports:20,wifiReports:30,dropped:0,
 tx:{enabled:false,timeSynced:false,mode:'single',standard:'astm',uasId:'TEST-SAVED',opId:'TEST-OPERATOR',lat:31.23,lon:121.47,alt:70,opLat:31.23,opLon:121.47,opAlt:10,duration:60,height:60,heading:90,speed:12.5,verticalSpeed:0.5,telemetryProfile:profile,simulation:{count:200,seed:1234,standard:'astm',wifi:true,ble:true}},
 radio:{wifiQuarterDbm:8,bleDbm:-12,wifiActualDbm:2,bleActualDbm:-12,wifiOptions:[{value:8,dbm:2}],bleOptions:[{value:-12,dbm:-12}],wifiScan:1,bleScan:1,rssiFloor:-127},led:{mode:'detect',pin:48}};}
function roster(count=200,radiusM=5000,seed=1234,standard='astm'){return {count,seed,duration:60,radiusM,standard,centerLat:31.23,centerLon:121.47,modelIndex:-1,models:['mini5pro'],elapsedMs:18000,telemetryProfile:profile,timeSynced:false,items:Array.from({length:count},(_,i)=>({sn:`1581F9DE24A7K3M9Q${String(i).padStart(3,'0')}`,model:'mini5pro',operatorId:'CHN8K4M29P7X3Q1A',phase:'cruise',opDistM:3.2,lat:31.23+i*0.0001,lon:121.47,alt:70,height:60,speed:8.5,verticalSpeed:0.5,heading:90,opLat:31.23,opLon:121.47,opAlt:11.5,takeoffLat:31.23002,takeoffLon:121.47002,takeoffAlt:10}))};}
(async()=>{
 const browser=await chromium.launch({headless:true,...(process.env.RID_CHROME_PATH?{executablePath:process.env.RID_CHROME_PATH}:{})});
 try{
  for(const mobile of [false,true]){
   const context=await browser.newContext({viewport:mobile?{width:390,height:844}:{width:1440,height:1000},isMobile:mobile,hasTouch:mobile});
   const page=await context.newPage(),errors=[],requests=[],state=fixture();page.on('pageerror',e=>errors.push(e.message));
   await context.route('**/*',async route=>{
    const url=new URL(route.request().url());if(url.hostname!=='rid.test')return route.abort();
    if(Object.hasOwn(assets,url.pathname))return route.fulfill({body:assets[url.pathname],contentType:url.pathname==='/'?'text/html':'application/javascript'});
    const body=Object.fromEntries(new URLSearchParams(route.request().postData()||''));requests.push({path:url.pathname,body});
    if(url.pathname==='/api/config')return route.fulfill({json:{ssid:'RID-Test-ESP32',open:true}});
    if(url.pathname==='/api/simulation')return route.fulfill({json:roster()});
    if(url.pathname==='/api/simulation/config'){const cnt=Number(body.count)||200,rad=Number(body.radiusM)||5000,std=body.standard||'astm';state.tx.simulation.count=cnt;state.tx.simulation.standard=std;return route.fulfill({json:roster(cnt,rad,5678,std)});}
    if(url.pathname==='/api/tx/save'||url.pathname==='/api/tx/start'){
     for(const [k,v] of Object.entries(body))if(k!=='utcMs')state.tx[k]=['uasId','opId','standard'].includes(k)?v:Number(v);
     if(url.pathname.endsWith('/start'))Object.assign(state.tx,{enabled:true,timeSynced:!!body.utcMs,mode:'single',remaining:60,ble:true,wifi:true});
    }
    if(url.pathname==='/api/simulation/start')Object.assign(state.tx,{enabled:true,timeSynced:!!body.utcMs,mode:'simulation',remaining:60});
    if(url.pathname==='/api/tx/stop')state.tx.enabled=false;
    return route.fulfill({json:state});
   });
   await page.goto('http://rid.test/');await page.waitForFunction(()=>document.querySelector('#link').textContent==='设备已连接');
   // Verify unified Wi-Fi + BLE signal detection UI & live radar map
   assert.equal(await page.locator('[data-source]').count(),0);
   assert.match(await page.locator('#detectSummary').textContent(),/共 1 架 · Wi-Fi \+ BLE 双通道 1 架/);
   assert.match(await page.locator('#detectGpsCount').textContent(),/1 架有实时定位/);
   assert.match(await page.locator('.device .source.dual').textContent(),/Wi-Fi \+ BLE/);
   await page.locator('[data-locate="1581F9DE24A7K3M9Q1B0"]').click();
   const selText=await page.locator('#detectSelected').textContent();
   assert.match(selText,/飞行器实时位置/);
   assert.match(selText,/起飞点/);
   assert.match(selText,/飞手位置/);
   assert.match(selText,/返航点/);
   assert.match(selText,/31\.2316000/);
   await page.locator('#detectLayerSwitch [data-layer="gaode-sat"]').click();
   assert.equal(await page.locator('#detectLayerSwitch [data-layer="gaode-sat"]').getAttribute('aria-pressed'),'true');
   await page.locator('.device > summary').first().click();
   await page.locator('.proto-inspector > summary').first().click();
   const protoText=await page.locator('.proto-inspector').first().textContent();
   assert.match(protoText,/OUI FA:0B:BC/);
   assert.match(protoText,/SSID RID-SIMULATED/);
   assert.match(protoText,/CAAC-2026-8899/);
   assert.match(protoText,/报文集签名/);
   assert.match(protoText,/F2 19 05 02/);
   assert.equal(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth),true);
   await page.locator('[data-tab="transmit"]').click();
   await page.locator('#txStandard').selectOption('dual');
   assert.match(await page.locator('#previewStd').textContent(),/双标准同发/);
   const expected={height:'86.5',heading:'270',speed:'15.25',verticalSpeed:'-1.5'};
   for(const [key,value] of Object.entries(expected))await page.locator('#'+key).fill(value);
   assert.match(await page.locator('#previewMotion').textContent(),/86.5 m · 270°/);
   assert.match(await page.locator('#previewSpeed').textContent(),/15.25 \/ -1.5 m\/s/);
   await page.locator('#saveTx').click();await page.waitForFunction(()=>document.querySelector('#toast').textContent==='参数已保存，未开启发射');
   const saved=requests.findLast(x=>x.path==='/api/tx/save');for(const [k,v] of Object.entries(expected))assert.equal(saved.body[k],v);assert.equal(saved.body.utcMs,undefined);assert.equal(state.tx.enabled,false);
   const before=Date.now();await page.locator('#startTx').click();await page.waitForFunction(()=>document.querySelector('#actualTx').textContent==='BLE + Wi-Fi');
   const sent=requests.findLast(x=>x.path==='/api/tx/start');assert(Number(sent.body.utcMs)>=before && Number(sent.body.utcMs)<=Date.now());assert.equal(sent.body.standard,'dual');
   for(const [k,v] of Object.entries(expected))assert.equal(sent.body[k],v);
   assert.match(await page.locator('#singleClock').textContent(),/已校时/);
   assert.equal(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth),true);
   if(process.env.RID_SCREENSHOT_DIR){fs.mkdirSync(process.env.RID_SCREENSHOT_DIR,{recursive:true});await page.screenshot({path:path.join(process.env.RID_SCREENSHOT_DIR,mobile?'single-mobile.png':'single-desktop.png'),fullPage:true});}
   await page.locator('#globalStop').click();await page.waitForFunction(()=>document.querySelector('#liveStrip').hidden);
   await page.locator('[data-txmode="simulation"]').click();await page.waitForFunction(()=>!document.querySelector('#startSim').disabled);
   await page.locator('.sim-roster summary').click();assert.equal(await page.locator('#simRoster tr').count(),200);
   assert.match(await page.locator('#simRoster tr').first().textContent(),/相对起飞点 60.0 m/);
   assert.match(await page.locator('#simRoster tr').first().textContent(),/运镜巡航/);
   assert.match(await page.locator('#simRoster tr').first().textContent(),/ID CHN8K4M29P7X3Q1A/);
   assert.match(await page.locator('#simRoster tr').first().textContent(),/距飞手 3.2 m/);
   assert.equal(await page.locator('#simRadius').inputValue(),'5000');
   assert.match(await page.locator('#simRadiusLabel').textContent(),/半径 5 km/);
   assert.match(await page.locator('#simPhases').textContent(),/运镜巡航 200/);
   assert.match(await page.locator('#simPhases').textContent(),/已关机 0/);
   // Test custom radius (m / km switch -> 3.5 km -> 3500 m) with 200 drones
   await page.locator('#simRadius').selectOption('custom');
   assert.equal(await page.locator('#simCustomRadiusWrap').isHidden(),false);
   await page.locator('#simRadiusUnit').selectOption('km');
   await page.locator('#simRadiusCustomVal').fill('3.5');
   await page.locator('#applySimConfig').click();
   await page.waitForFunction(()=>document.querySelector('#toast').textContent.includes('已应用中心、半径与设备配置'));
   const cfgReq=requests.findLast(x=>x.path==='/api/simulation/config');
   assert.equal(cfgReq.body.radiusM,'3500');
   assert.equal(cfgReq.body.count,'200');
   assert.match(await page.locator('#simRadiusLabel').textContent(),/半径 3\.5 km/);
   await page.locator('#simStandard').selectOption('dual');
   const simBefore=Date.now();await page.locator('#startSim').click();await page.waitForFunction(()=>document.querySelector('#actualTx').textContent==='200 台虚拟设备轮播');
   const sim=requests.findLast(x=>x.path==='/api/simulation/start');assert.equal(sim.body.seed,'5678');assert.equal(sim.body.standard,'dual');assert(Number(sim.body.utcMs)>=simBefore && Number(sim.body.utcMs)<=Date.now());assert.match(await page.locator('#simClock').textContent(),/已校时/);
   assert.equal(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth),true);
   if(process.env.RID_SCREENSHOT_DIR)await page.screenshot({path:path.join(process.env.RID_SCREENSHOT_DIR,mobile?'fleet-mobile.png':'fleet-desktop.png'),fullPage:true});
   await page.locator('#stopSim').click();await page.waitForFunction(()=>document.querySelector('#liveStrip').hidden);
   await page.locator('[data-txmode="single"]').click();await page.locator('#defaults').click();assert.equal(await page.locator('#height').inputValue(),'30');assert.equal(await page.locator('#speed').inputValue(),'0');
   await page.locator('#speed').fill('-1');assert.equal(await page.locator('#txForm').evaluate(f=>f.checkValidity()),false);
   assert.deepEqual(errors,[]);await context.close();console.log(`PASS ${mobile?'mobile':'desktop'}: fields, preview, save, UTC single/fleet start, roster, validation and responsive layout`);
  }
 }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
