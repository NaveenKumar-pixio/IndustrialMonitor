/*
  IndusTrack v4 — Maximum compatibility build
  ESP8266 + DHT11 + ZMPT101B + MPU6050 + I2C LCD + Buzzer

  WHAT CHANGED FROM v3:
  - Removed SSE (EventSource) — replaced with plain XHR polling
  - /data returns a plain comma-separated string, NOT JSON
    (avoids any JSON parse errors on malformed floats from String())
  - Added /ping endpoint to test server is alive
  - Added /debug endpoint showing raw sensor values
  - loop() still staggered to avoid blocking WiFi stack
  - HTML uses XMLHttpRequest (more reliable than fetch on embedded servers)
  - Update interval = 3000ms (gives ESP plenty of time to respond)
*/

#include <ESP8266WiFi.h>
#include <ESPAsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <DHT.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// ── Config ────────────────────────────────────────────────────────────────────
const char* WIFI_SSID = "Indus";
const char* WIFI_PASS = "12345678";

// GPIO2 = D4 is a boot-strapping pin (pulled HIGH by onboard LED).
// This interferes with DHT11's open-drain protocol → constant NaN reads.
// Use GPIO14 = D5 instead (no boot conflict, safe for DHT).
// If you cannot rewire, change back to 2 — but add a 10kΩ pullup to 3.3V on the data line.
#define DHTPIN      14     // D5 — recommended. Change to 2 (D4) if wiring is fixed
#define DHTTYPE     DHT11
#define ZMPT_PIN    A0
#define BUZZER_PIN  0

const float CALIB_FACTOR = 100.0;   // tune: real_voltage / rmsRaw_printed
const int   MAINS_HZ     = 50;
const int   NUM_SAMPLES  = (1000000 / MAINS_HZ / 200) * 2; // 200 @ 200µs = 40ms

const float TEMP_MAX  = 40.0;
const float VOLT_MAX  = 250.0;
const float ACCEL_MAX = 10.0;

// ── Objects ───────────────────────────────────────────────────────────────────
DHT               dht(DHTPIN, DHTTYPE);
Adafruit_MPU6050  mpu;
LiquidCrystal_I2C lcd(0x27, 16, 2);
AsyncWebServer    server(80);

// ── Sensor globals ────────────────────────────────────────────────────────────
// Init to 0 so it's obvious if DHT reads are failing (was 25.0/50.0 — masked failures)
float gT=0.0,  gH=0.0,  gV=0.0;
float gAX=0, gAY=0, gAZ=9.8;
float gGX=0, gGY=0, gGZ=0;
bool  gClip=false;
float gOffset=512.0;

// ── Loop stagger ──────────────────────────────────────────────────────────────
int           step      = 0;
unsigned long lastStep  = 0;        // will be set in setup() to delay first read
const long    STEP_MS   = 700;      // 4 steps × 700ms = 2.8s full cycle

// ─────────────────────────────────────────────────────────────────────────────
//  HTML — all inline, no external fonts (avoids network dependency)
// ─────────────────────────────────────────────────────────────────────────────
const char PAGE[] PROGMEM = R"===(
<!DOCTYPE html><html lang="en"><head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>IndusTrack</title>
<style>
*{box-sizing:border-box;margin:0;padding:0}
body{background:#0a0c0f;color:#c8d8e8;font-family:'Courier New',monospace;min-height:100vh}
header{
  display:flex;align-items:center;justify-content:space-between;
  padding:14px 24px;background:#0d1117;border-bottom:1px solid #1e2530;
  position:sticky;top:0;z-index:9;
}
.logo{font-size:1.2rem;font-weight:bold;letter-spacing:.2em;color:#00e5ff}
.status{font-size:.75rem;display:flex;align-items:center;gap:8px}
.dot{width:8px;height:8px;border-radius:50%;background:#333;transition:background .3s}
.dot.ok{background:#39ff14;animation:blink 1.4s step-start infinite}
.dot.err{background:#ff2d55}
@keyframes blink{0%,100%{opacity:1}50%{opacity:.3}}
#lbl{color:#4a5a6a} #lbl.ok{color:#39ff14} #lbl.err{color:#ff2d55}
#clock{color:#00e5ff;margin-left:12px}

main{max-width:960px;margin:0 auto;padding:20px 16px}
.alert{
  display:none;background:rgba(255,45,85,.1);border:1px solid #ff2d55;
  border-radius:4px;padding:10px 14px;margin-bottom:14px;
  font-size:.8rem;color:#ff2d55;letter-spacing:.1em;
  animation:fa .8s step-start infinite;
}
.alert.on{display:block}
@keyframes fa{0%,100%{border-color:#ff2d55}50%{border-color:transparent}}

.grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(280px,1fr));gap:12px}
.card{
  background:#111418;border:1px solid #1e2530;border-radius:4px;
  padding:18px 18px 14px;position:relative;overflow:hidden;
  transition:border-color .3s;
}
.card::before{
  content:'';position:absolute;top:0;left:0;right:0;height:2px;
  background:linear-gradient(90deg,var(--ac,#00e5ff),transparent);
}
.card.c2{--ac:#ff6b35} .card.c3{--ac:#39ff14} .card.cw{--ac:#ffcc00}
.card.alert-on{border-color:#ff2d55!important}

.clbl{font-size:.65rem;letter-spacing:.2em;text-transform:uppercase;color:#4a5a6a;margin-bottom:7px}
.val{font-size:2.8rem;color:#fff;line-height:1;transition:color .3s}
.val .u{font-size:.9rem;color:#4a5a6a;margin-left:4px}
.val.changed{color:#00e5ff}

.bar-track{height:3px;background:#1e2530;border-radius:2px;margin-top:10px;overflow:hidden}
.bar-fill{height:100%;border-radius:2px;background:var(--ac,#00e5ff);transition:width .6s ease}
.bar-fill.w{background:#ffcc00} .bar-fill.d{background:#ff2d55}
.bar-meta{display:flex;justify-content:space-between;font-size:.6rem;color:#4a5a6a;margin-top:3px}

.imu{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;margin-top:8px}
.ic{background:#0c0f13;border:1px solid #1e2530;border-radius:3px;padding:7px;text-align:center}
.ic .a{font-size:.58rem;letter-spacing:.15em;text-transform:uppercase;color:#4a5a6a}
.ic .v{font-size:.95rem;color:#fff;margin-top:2px;transition:color .3s}
.ic .v.changed{color:#00e5ff}

.clip{display:none;font-size:.65rem;color:#ffcc00;margin-top:5px}
.clip.on{display:block}

.sparkwrap{margin-top:10px}
.sparkwrap canvas{width:100%;height:42px;display:block}
.slbl{display:flex;justify-content:space-between;font-size:.58rem;color:#4a5a6a;margin-top:2px}

footer{text-align:center;padding:16px;border-top:1px solid #1e2530;margin-top:18px;font-size:.65rem;color:#4a5a6a}

/* ── debug panel (hidden by default, show with ?debug in URL) ── */
#debug{
  display:none;background:#0d1117;border:1px solid #1e2530;border-radius:4px;
  padding:12px;margin-bottom:14px;font-size:.7rem;color:#4a5a6a;
  white-space:pre-wrap;
}
#debug.on{display:block}
</style>
</head>
<body>

<header>
  <div class="logo">INDUS<span style="color:#fff">TRACK</span></div>
  <div class="status">
    <div class="dot" id="dot"></div>
    <span id="lbl">CONNECTING</span>
    <span id="clock">--:--:--</span>
  </div>
</header>

<main>
  <div class="alert" id="alert">&#9888; THRESHOLD EXCEEDED</div>
  <div id="debug"></div>

  <div class="grid">

    <div class="card" id="card-t">
      <div class="clbl">Temperature</div>
      <div class="val" id="T">--<span class="u">°C</span></div>
      <div class="bar-track"><div class="bar-fill" id="bt" style="width:0%"></div></div>
      <div class="bar-meta"><span>0°C</span><span>thr 40°C</span><span>80°C</span></div>
      <div class="sparkwrap"><canvas id="sk-t" height="42"></canvas><div class="slbl"><span>60s ago</span><span>now</span></div></div>
    </div>

    <div class="card c3">
      <div class="clbl">Humidity</div>
      <div class="val" id="H">--<span class="u">%RH</span></div>
      <div class="bar-track"><div class="bar-fill" id="bh" style="width:0%;background:#39ff14"></div></div>
      <div class="bar-meta"><span>0%</span><span></span><span>100%</span></div>
    </div>

    <div class="card c2">
      <div class="clbl">AC Voltage (RMS)</div>
      <div class="val" id="V">--<span class="u">V</span></div>
      <div class="bar-track"><div class="bar-fill" id="bv" style="width:0%;background:#ff6b35"></div></div>
      <div class="bar-meta"><span>0V</span><span>thr 250V</span><span>300V</span></div>
      <div class="clip" id="clip">&#9888; ADC CLIPPING — reduce pot gain</div>
      <div class="sparkwrap"><canvas id="sk-v" height="42"></canvas><div class="slbl"><span>60s ago</span><span>now</span></div></div>
    </div>

    <div class="card cw">
      <div class="clbl">Accelerometer (m/s²)</div>
      <div class="imu">
        <div class="ic"><div class="a">X</div><div class="v" id="aX">--</div></div>
        <div class="ic"><div class="a">Y</div><div class="v" id="aY">--</div></div>
        <div class="ic"><div class="a">Z</div><div class="v" id="aZ">--</div></div>
      </div>
      <div class="bar-track" style="margin-top:10px"><div class="bar-fill" id="bm" style="width:0%;background:#ffcc00"></div></div>
      <div class="bar-meta"><span>Magnitude</span><span id="mag">-- m/s²</span></div>
    </div>

    <div class="card">
      <div class="clbl">Gyroscope (rad/s)</div>
      <div class="imu">
        <div class="ic"><div class="a">X</div><div class="v" id="gX">--</div></div>
        <div class="ic"><div class="a">Y</div><div class="v" id="gY">--</div></div>
        <div class="ic"><div class="a">Z</div><div class="v" id="gZ">--</div></div>
      </div>
    </div>

  </div>
</main>
<footer>IndusTrack v4 &nbsp;|&nbsp; ESP8266 · DHT11 · ZMPT101B · MPU6050</footer>

<script>
// ── debug mode: add ?debug to URL ───────────────────────────────────────────
const DEBUG = location.search.includes('debug');
if (DEBUG) document.getElementById('debug').classList.add('on');

// ── sparkline ────────────────────────────────────────────────────────────────
const N=30, hist={t:[],v:[]};
function ph(k,v){hist[k].push(v);if(hist[k].length>N)hist[k].shift();}
function drawSpark(id,data,col,lo,hi){
  const c=document.getElementById(id); if(!c)return;
  const W=c.offsetWidth||c.parentElement.offsetWidth||260, H=42;
  c.width=W; c.height=H;
  const x=c.getContext('2d'); x.clearRect(0,0,W,H);
  if(data.length<2)return;
  const rng=hi-lo||1;
  const pts=data.map((v,i)=>({x:i/(N-1)*W, y:H-((v-lo)/rng)*H*.82-H*.09}));
  const g=x.createLinearGradient(0,0,0,H);
  g.addColorStop(0,col+'44');g.addColorStop(1,col+'00');
  x.beginPath();x.moveTo(pts[0].x,H);
  pts.forEach(p=>x.lineTo(p.x,p.y));
  x.lineTo(pts[pts.length-1].x,H);x.closePath();
  x.fillStyle=g;x.fill();
  x.beginPath();x.moveTo(pts[0].x,pts[0].y);
  for(let i=1;i<pts.length;i++){
    const mx=(pts[i-1].x+pts[i].x)/2;
    x.bezierCurveTo(mx,pts[i-1].y,mx,pts[i].y,pts[i].x,pts[i].y);
  }
  x.strokeStyle=col;x.lineWidth=1.5;x.stroke();
}

// ── gauge ────────────────────────────────────────────────────────────────────
function gauge(id,pct,thr){
  const e=document.getElementById(id); if(!e)return;
  e.style.width=Math.min(pct,100)+'%';
  e.classList.toggle('w',pct>thr&&pct<=90);
  e.classList.toggle('d',pct>90);
}

// ── flash value briefly ──────────────────────────────────────────────────────
function flash(id){
  const e=document.getElementById(id); if(!e)return;
  e.classList.add('changed');
  setTimeout(()=>e.classList.remove('changed'),400);
}

// ── clock ─────────────────────────────────────────────────────────────────────
setInterval(()=>{
  const n=new Date();
  document.getElementById('clock').textContent=
    [n.getHours(),n.getMinutes(),n.getSeconds()].map(x=>String(x).padStart(2,'0')).join(':');
},1000);

// ── status helpers ───────────────────────────────────────────────────────────
function setOK(){
  document.getElementById('dot').className='dot ok';
  const l=document.getElementById('lbl');
  l.textContent='LIVE'; l.className='ok';
}
function setErr(msg){
  document.getElementById('dot').className='dot err';
  const l=document.getElementById('lbl');
  l.textContent=msg||'ERROR'; l.className='err';
}

// ── XHR poll — more reliable than fetch() on embedded servers ────────────────
// Response format (plain CSV, no JSON — avoids String() float issues):
//   temp,hum,volt,clip,aX,aY,aZ,gX,gY,gZ
// e.g.: 28.5,62.0,229.3,0,0.12,-0.05,9.81,0.001,0.002,-0.003
let failCount=0;

function poll(){
  const xhr = new XMLHttpRequest();
  xhr.timeout = 4000;   // 4s timeout

  xhr.onreadystatechange = function(){
    if(xhr.readyState !== 4) return;

    if(xhr.status === 200 && xhr.responseText){
      const raw = xhr.responseText.trim();

      if(DEBUG){
        document.getElementById('debug').textContent =
          'RAW: ' + raw + '\nStatus: ' + xhr.status + '\nTime: ' + new Date().toISOString();
      }

      const p = raw.split(',');
      if(p.length < 10){
        setErr('BAD DATA');
        if(DEBUG) document.getElementById('debug').textContent += '\nERR: only '+p.length+' fields';
        return;
      }

      const t=parseFloat(p[0]), h=parseFloat(p[1]), v=parseFloat(p[2]);
      const cl=parseInt(p[3]);
      const ax=parseFloat(p[4]),ay=parseFloat(p[5]),az=parseFloat(p[6]);
      const gx=parseFloat(p[7]),gy=parseFloat(p[8]),gz=parseFloat(p[9]);

      if(isNaN(t)||isNaN(h)||isNaN(v)){
        setErr('NaN');
        return;
      }

      failCount=0; setOK();

      // Temperature
      document.getElementById('T').innerHTML=t.toFixed(1)+'<span class="u">°C</span>';
      flash('T');
      gauge('bt',(t/80)*100,50);
      ph('t',t); drawSpark('sk-t',hist.t,'#00e5ff',0,80);
      document.getElementById('card-t').classList.toggle('alert-on',t>40);

      // Humidity
      document.getElementById('H').innerHTML=h.toFixed(1)+'<span class="u">%RH</span>';
      flash('H');
      gauge('bh',h,80);

      // Voltage
      document.getElementById('V').innerHTML=v.toFixed(1)+'<span class="u">V</span>';
      flash('V');
      gauge('bv',(v/300)*100,83);
      document.getElementById('clip').classList.toggle('on',cl===1);
      ph('v',v); drawSpark('sk-v',hist.v,'#ff6b35',150,300);

      // Accel
      document.getElementById('aX').textContent=ax.toFixed(2); flash('aX');
      document.getElementById('aY').textContent=ay.toFixed(2); flash('aY');
      document.getElementById('aZ').textContent=az.toFixed(2); flash('aZ');
      const mag=Math.sqrt(ax*ax+ay*ay+az*az);
      document.getElementById('mag').textContent=mag.toFixed(2)+' m/s²';
      gauge('bm',(mag/20)*100,50);

      // Gyro
      document.getElementById('gX').textContent=gx.toFixed(3); flash('gX');
      document.getElementById('gY').textContent=gy.toFixed(3); flash('gY');
      document.getElementById('gZ').textContent=gz.toFixed(3); flash('gZ');

      // Alert
      document.getElementById('alert').classList.toggle('on',t>40||v>250||mag>10);

    } else {
      failCount++;
      setErr('NO RESP ('+failCount+')');
      if(DEBUG) document.getElementById('debug').textContent=
        'HTTP '+xhr.status+'\nFails: '+failCount+'\n'+xhr.responseText;
    }
  };

  xhr.ontimeout = function(){
    failCount++;
    setErr('TIMEOUT ('+failCount+')');
  };

  xhr.onerror = function(){
    failCount++;
    setErr('NET ERR ('+failCount+')');
  };

  xhr.open('GET', '/data?t='+Date.now(), true);  // cache-bust with timestamp
  xhr.send();
}

// Start polling — 3s interval gives the ESP plenty of time
setInterval(poll, 3000);
poll();  // immediate first call
</script>
</body></html>
)===";

// ─────────────────────────────────────────────────────────────────────────────
//  Voltage RMS
// ─────────────────────────────────────────────────────────────────────────────
float readVoltage() {
  double sumSq = 0;
  int mn = 1023, mx = 0;

  for (int i = 0; i < NUM_SAMPLES; i++) {
    int r = analogRead(ZMPT_PIN);
    if (r < mn) mn = r;
    if (r > mx) mx = r;
    double c = r - gOffset;
    sumSq += c * c;
    delayMicroseconds(190);
    if (i % 10 == 9) yield();
  }

  gClip = (mx >= 1010 || mn <= 10);
  double rmsRaw = sqrt(sumSq / NUM_SAMPLES);
  float vpin = rmsRaw / 1023.0;
  float vac  = vpin * CALIB_FACTOR;

  Serial.printf("[VOLT] range=%d-%d rmsRaw=%.3f vpin=%.1fmV AC=%.1fV%s\n",
    mn, mx, rmsRaw, vpin*1000, vac, gClip?" [CLIP]":"");
  return vac;
}

// ─────────────────────────────────────────────────────────────────────────────
//  Build CSV response  (simpler than JSON, no String float issues)
// ─────────────────────────────────────────────────────────────────────────────
String buildCSV() {
  char buf[120];
  snprintf(buf, sizeof(buf),
    "%.1f,%.1f,%.1f,%d,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f",
    gT, gH, gV, (int)gClip,
    gAX, gAY, gAZ,
    gGX, gGY, gGZ
  );
  return String(buf);
}

// ─────────────────────────────────────────────────────────────────────────────
//  Setup
// ─────────────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n\n=== IndusTrack v4 ===");
  Serial.printf("NUM_SAMPLES=%d (%.1fms)\n", NUM_SAMPLES, NUM_SAMPLES*0.2);

  // Sensors
  dht.begin();
  Wire.begin();
  Wire.setClock(100000);  // 100kHz I2C — stable under WiFi load

  if (!mpu.begin()) {
    Serial.println("MPU6050 NOT FOUND");
    while (1) delay(10);
  }
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_5_HZ);

  lcd.init();
  lcd.backlight();
  lcd.print("IndusTrack v4");

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  // DHT11 needs at least 1-2 seconds after power-on before first read
  Serial.println("Waiting 2s for DHT11 warmup...");
  lcd.setCursor(0,1); lcd.print("DHT warmup...");
  delay(2000);

  // ZMPT offset calibration
  Serial.println("Calibrating offset — keep AC disconnected...");
  lcd.setCursor(0,1); lcd.print("Cal offset...");
  double s = 0;
  for (int i = 0; i < 2000; i++) {
    s += analogRead(ZMPT_PIN);
    delayMicroseconds(200);
    if (i % 200 == 199) yield();
  }
  gOffset = s / 2000.0;
  Serial.printf("Offset = %.2f\n", gOffset);

  // WiFi
  lcd.clear(); lcd.print("WiFi...");
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("Connecting");
  int tries = 0;
  while (WiFi.status() != WL_CONNECTED && tries++ < 30) {
    delay(500); Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("IP: " + WiFi.localIP().toString());
    lcd.clear(); lcd.print(WiFi.localIP().toString());
  } else {
    Serial.println("WiFi FAILED");
    lcd.setCursor(0,1); lcd.print("WiFi FAILED");
  }

  // ── Routes ──────────────────────────────────────────────────────────────
  // Root — serve dashboard
  server.on("/", HTTP_GET, [](AsyncWebServerRequest* req) {
    req->send_P(200, "text/html", PAGE);
  });

  // /ping — quick alive check (open this in browser to confirm server works)
  server.on("/ping", HTTP_GET, [](AsyncWebServerRequest* req) {
    req->send(200, "text/plain", "OK");
  });

  // /data — CSV sensor values  
  server.on("/data", HTTP_GET, [](AsyncWebServerRequest* req) {
    AsyncWebServerResponse* res = req->beginResponse(200, "text/plain", buildCSV());
    res->addHeader("Access-Control-Allow-Origin", "*");
    res->addHeader("Cache-Control", "no-store");
    req->send(res);
  });

  // /debug — human-readable values (open in browser to verify readings)
  server.on("/debug", HTTP_GET, [](AsyncWebServerRequest* req) {
    char buf[300];
    snprintf(buf, sizeof(buf),
      "IndusTrack v4 Debug\n"
      "-------------------\n"
      "Temp   : %.1f C\n"
      "Hum    : %.1f %%\n"
      "Voltage: %.1f V\n"
      "Clipping:%d\n"
      "Accel  : X=%.3f Y=%.3f Z=%.3f m/s2\n"
      "Gyro   : X=%.4f Y=%.4f Z=%.4f rad/s\n"
      "Offset : %.2f\n"
      "Uptime : %lus\n",
      gT, gH, gV, (int)gClip,
      gAX, gAY, gAZ,
      gGX, gGY, gGZ,
      gOffset,
      millis()/1000
    );
    req->send(200, "text/plain", buf);
  });

  server.begin();
  Serial.println("Server started");
  Serial.println("Dashboard : http://" + WiFi.localIP().toString() + "/");
  Serial.println("Ping test : http://" + WiFi.localIP().toString() + "/ping");
  Serial.println("Debug     : http://" + WiFi.localIP().toString() + "/debug");
  lcd.setCursor(0,1); lcd.print("Ready");

  // Delay first loop sensor read so DHT has settled fully
  lastStep = millis();
}

// ─────────────────────────────────────────────────────────────────────────────
//  Loop — staggered sensor reads (one per 700ms pass)
//  This keeps each loop() pass short so WiFi stack is never starved
// ─────────────────────────────────────────────────────────────────────────────
void loop() {
  unsigned long now = millis();
  if (now - lastStep < (unsigned long)STEP_MS) return;
  lastStep = now;

  switch (step % 4) {

    case 0: {  // DHT11 — retry up to 3 times, enforce 2s minimum between reads
      static unsigned long lastDHTread = 0;
      unsigned long n2 = millis();
      if (n2 - lastDHTread < 2000) {
        Serial.println("[DHT ] skipped — too soon (<2s since last read)");
        break;
      }
      lastDHTread = n2;

      float t = NAN, h = NAN;
      for (int attempt = 1; attempt <= 3; attempt++) {
        t = dht.readTemperature();
        h = dht.readHumidity();
        if (!isnan(t) && !isnan(h)) break;
        Serial.printf("[DHT ] attempt %d failed (NaN) — retrying in 250ms\n", attempt);
        delay(250);
      }

      if (!isnan(t) && !isnan(h)) {
        gT = t; gH = h;
        Serial.printf("[DHT ] OK  T=%.1f C  H=%.1f %%\n", gT, gH);
      } else {
        Serial.println("[DHT ] ERROR: all 3 attempts returned NaN");
        Serial.println("       Check: wiring, pullup resistor, pin conflict");
        Serial.printf("       DHTPIN=%d  (D4=2 has boot conflict, prefer D5=14)\n", DHTPIN);
        // gT/gH keep last good value
      }
      break;
    }

    case 1: {  // MPU6050
      sensors_event_t a, g, tmp;
      mpu.getEvent(&a, &g, &tmp);
      gAX=a.acceleration.x; gAY=a.acceleration.y; gAZ=a.acceleration.z;
      gGX=g.gyro.x;         gGY=g.gyro.y;         gGZ=g.gyro.z;
      Serial.printf("[MPU ] AX=%.2f AY=%.2f AZ=%.2f\n", gAX, gAY, gAZ);
      break;
    }

    case 2: {  // ZMPT101B voltage
      gV = readVoltage();
      break;
    }

    case 3: {  // LCD + buzzer (no sensor I/O, just output)
      lcd.clear();
      lcd.setCursor(0,0);
      lcd.print("T:" + String(gT,1) + "C H:" + String(gH,0) + "%");
      lcd.setCursor(0,1);
      lcd.print("V:" + String(gV,0) + " Ax:" + String(gAX,1));

      float mag = sqrt(gAX*gAX + gAY*gAY + gAZ*gAZ);
      bool alert = gT>TEMP_MAX || gV>VOLT_MAX || mag>ACCEL_MAX;
      digitalWrite(BUZZER_PIN, alert ? HIGH : LOW);
      break;
    }
  }

  step++;
}
