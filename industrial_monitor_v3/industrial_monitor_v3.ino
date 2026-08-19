/*********
  IndusTrack v3 — IoT Industrial Monitor
  ESP8266 + DHT11 + ZMPT101B + MPU6050 + I2C LCD + Buzzer

  WHY DATA WASN'T UPDATING (all three root causes fixed here):
  ────────────────────────────────────────────────────────────
  1. fetch() polling is unreliable on ESP8266 AsyncWebServer because
     the server callbacks fire from the network ISR — if loop() is busy
     reading sensors the reply gets queued and the browser times out.
     FIX: Use Server-Sent Events (SSE). The ESP *pushes* data to the
     browser over a single persistent connection — no polling, no
     missed requests.

  2. I2C (Wire) transactions for MPU6050 and LCD temporarily disable
     interrupts on ESP8266, which drops incoming TCP ACKs and kills
     open connections.
     FIX: Stagger sensor reads — one sensor per loop() pass, 500ms apart.

  3. ZMPT101B voltage sampling blocked the CPU for 40ms.
     FIX: Use delayMicroseconds(190) + yield() so the WiFi stack
     gets CPU time between every 10 ADC samples.

  VOLTAGE CALIBRATION:
  ────────────────────
  1. Set CALIB_FACTOR = 1.0, flash, open Serial Monitor
  2. Connect a known AC source (mains 230V)
  3. Note the printed "rmsRaw" value
  4. Set CALIB_FACTOR = 230.0 / rmsRaw  (e.g. if rmsRaw=2.31 → 99.6)
  5. Reflash — done.
*********/

#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <ESPAsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <Adafruit_Sensor.h>
#include <DHT.h>
#include <Adafruit_MPU6050.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// ── WiFi ──────────────────────────────────────────────────────────────────────
const char* ssid     = "Indus";
const char* password = "12345678";

// ── Pins ──────────────────────────────────────────────────────────────────────
#define DHTPIN      2      // GPIO2 = D4
#define DHTTYPE     DHT11
#define ZMPT_PIN    A0
#define BUZZER_PIN  0      // GPIO0 = D3

// ── Voltage RMS constants ─────────────────────────────────────────────────────
const float CALIB_FACTOR      = 100.0;  // ← tune per calibration note above
const int   MAINS_HZ          = 50;
const int   CYCLES_TO_SAMPLE  = 2;
const int   SAMPLE_US         = 200;    // 200µs → 5kHz sample rate
// 200 samples × 200µs = 40ms = exactly 2 cycles of 50Hz
const int   NUM_SAMPLES       = (1000000 / MAINS_HZ / SAMPLE_US) * CYCLES_TO_SAMPLE;

// ── Thresholds ────────────────────────────────────────────────────────────────
const float TEMP_THRESHOLD  = 40.0;
const float VOLT_THRESHOLD  = 250.0;
const float ACCEL_THRESHOLD = 10.0;

// ── Sensor objects ────────────────────────────────────────────────────────────
DHT              dht(DHTPIN, DHTTYPE);
Adafruit_MPU6050 mpu;
LiquidCrystal_I2C lcd(0x27, 16, 2);

// ── Global sensor data (written by loop, read by SSE callback) ────────────────
volatile float gTemp=0, gHum=0, gVolt=0;
volatile float gAX=0,   gAY=0,  gAZ=0;
volatile float gGX=0,   gGY=0,  gGZ=0;
volatile bool  gClip=false;
float          OFFSET = 512.0;  // auto-calibrated

// ── SSE event source ──────────────────────────────────────────────────────────
AsyncWebServer   server(80);
AsyncEventSource events("/events");

// ── Staggered sensor timing ───────────────────────────────────────────────────
// We spread sensor reads across multiple loop() passes so no single pass
// blocks long enough to starve the WiFi stack.
enum SensorStep { STEP_DHT=0, STEP_MPU, STEP_VOLT, STEP_SEND, STEP_COUNT };
int           sensorStep    = STEP_DHT;
unsigned long stepMillis    = 0;
const long    STEP_INTERVAL = 600;   // ms between steps  (full cycle = 2.4s)

// ── HTML ──────────────────────────────────────────────────────────────────────
const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE HTML>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>IndusTrack</title>
<link rel="preconnect" href="https://fonts.googleapis.com">
<link href="https://fonts.googleapis.com/css2?family=Share+Tech+Mono&family=Rajdhani:wght@400;600;700&display=swap" rel="stylesheet">
<style>
:root{
  --bg:#0a0c0f; --panel:#111418; --border:#1e2530;
  --c1:#00e5ff; --c2:#ff6b35; --c3:#39ff14;
  --warn:#ffcc00; --danger:#ff2d55;
  --text:#c8d8e8; --dim:#4a5a6a;
  --mono:'Share Tech Mono',monospace;
  --ui:'Rajdhani',sans-serif;
}
*{box-sizing:border-box;margin:0;padding:0}
body{background:var(--bg);color:var(--text);font-family:var(--ui);min-height:100vh;overflow-x:hidden}
body::before{
  content:'';position:fixed;inset:0;pointer-events:none;z-index:999;
  background:repeating-linear-gradient(0deg,transparent,transparent 2px,rgba(0,0,0,.07) 2px,rgba(0,0,0,.07) 4px);
}

/* ── header ── */
header{
  display:flex;align-items:center;justify-content:space-between;
  padding:16px 28px;border-bottom:1px solid var(--border);
  background:linear-gradient(90deg,#0d1117,#111820);
  position:sticky;top:0;z-index:10;
}
.logo{display:flex;align-items:center;gap:12px}
.logo-hex{
  width:34px;height:34px;background:var(--c1);
  clip-path:polygon(50% 0%,100% 25%,100% 75%,50% 100%,0% 75%,0% 25%);
  animation:hex-pulse 3s ease-in-out infinite;
}
@keyframes hex-pulse{0%,100%{box-shadow:0 0 0 0 rgba(0,229,255,.4)}50%{box-shadow:0 0 0 14px rgba(0,229,255,0)}}
.logo-name{font-size:1.3rem;font-weight:700;letter-spacing:.18em;text-transform:uppercase}
.logo-name span{color:var(--c1)}
.hdr-right{display:flex;align-items:center;gap:16px;font-family:var(--mono);font-size:.72rem;color:var(--dim)}
.conn-dot{width:8px;height:8px;border-radius:50%;background:var(--dim);transition:background .3s}
.conn-dot.live{background:var(--c3);animation:blink 1.4s step-start infinite}
.conn-dot.dead{background:var(--danger)}
@keyframes blink{0%,100%{opacity:1}50%{opacity:.2}}
#conn-label{transition:color .3s}
#clock{color:var(--c1)}

/* ── layout ── */
main{max-width:1100px;margin:0 auto;padding:22px 18px}
.alert{
  display:none;align-items:center;gap:10px;
  background:rgba(255,45,85,.07);border:1px solid var(--danger);
  border-radius:4px;padding:10px 16px;margin-bottom:16px;
  font-size:.82rem;font-weight:600;color:var(--danger);
  letter-spacing:.06em;text-transform:uppercase;
  animation:flash .8s step-start infinite;
}
.alert.on{display:flex}
@keyframes flash{0%,100%{border-color:var(--danger)}50%{border-color:transparent}}

.grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(300px,1fr));gap:14px}

/* ── card ── */
.card{
  background:var(--panel);border:1px solid var(--border);
  border-radius:4px;padding:20px 20px 16px;
  position:relative;overflow:hidden;
  transition:border-color .3s;
}
.card::after{
  content:'';position:absolute;top:0;left:0;right:0;height:2px;
  background:linear-gradient(90deg,var(--c1),transparent);
}
.card.c2::after{background:linear-gradient(90deg,var(--c2),transparent)}
.card.c3::after{background:linear-gradient(90deg,var(--c3),transparent)}
.card.cw::after{background:linear-gradient(90deg,var(--warn),transparent)}
.card.alert-on{border-color:var(--danger)!important}

.lbl{
  font-size:.68rem;font-weight:600;letter-spacing:.2em;text-transform:uppercase;
  color:var(--dim);display:flex;align-items:center;gap:6px;margin-bottom:8px;
}
.lbl-dot{width:6px;height:6px;border-radius:50%;background:var(--c1)}
.c2 .lbl-dot{background:var(--c2)} .c3 .lbl-dot{background:var(--c3)} .cw .lbl-dot{background:var(--warn)}

.bigval{font-family:var(--mono);font-size:3rem;line-height:1;color:#fff}
.bigval .u{font-size:.95rem;color:var(--dim);margin-left:4px;letter-spacing:.05em;vertical-align:middle}

/* ── gauge ── */
.gtrack{height:4px;background:var(--border);border-radius:2px;margin-top:11px;overflow:hidden}
.gfill{
  height:100%;border-radius:2px;background:var(--c1);
  transition:width .7s cubic-bezier(.4,0,.2,1),background .3s;
}
.gfill.w{background:var(--warn)} .gfill.d{background:var(--danger)}
.c2 .gfill{background:var(--c2)} .c3 .gfill{background:var(--c3)} .cw .gfill{background:var(--warn)}
.gmeta{display:flex;justify-content:space-between;font-family:var(--mono);font-size:.64rem;color:var(--dim);margin-top:3px}

/* ── sparkline ── */
.spark{margin-top:12px}
.spark canvas{width:100%;height:46px;display:block}
.spark-lbl{display:flex;justify-content:space-between;font-family:var(--mono);font-size:.6rem;color:var(--dim);margin-top:2px}

/* ── imu grid ── */
.imu{display:grid;grid-template-columns:repeat(3,1fr);gap:7px;margin-top:6px}
.imu-cell{background:#0c0f13;border:1px solid var(--border);border-radius:3px;padding:8px;text-align:center}
.imu-cell .ax{font-size:.6rem;font-weight:700;letter-spacing:.15em;text-transform:uppercase;color:var(--dim)}
.imu-cell .vl{font-family:var(--mono);font-size:1rem;color:#fff;margin-top:2px}

/* ── volt wave SVG ── */
.vrow{display:grid;grid-template-columns:1fr 80px;align-items:center;gap:10px}
.wave-svg{width:80px;height:34px;opacity:.55}
.clip-warn{display:none;font-family:var(--mono);font-size:.68rem;color:var(--warn);margin-top:6px}
.clip-warn.on{display:block}

footer{
  text-align:center;padding:18px;border-top:1px solid var(--border);margin-top:20px;
  font-family:var(--mono);font-size:.67rem;color:var(--dim);
}
</style>
</head>
<body>

<header>
  <div class="logo">
    <div class="logo-hex"></div>
    <div class="logo-name">INDUS<span>TRACK</span></div>
  </div>
  <div class="hdr-right">
    <div class="conn-dot" id="conn-dot"></div>
    <span id="conn-label">CONNECTING…</span>
    &nbsp;|&nbsp;
    <span id="clock">--:--:--</span>
  </div>
</header>

<main>
  <div class="alert" id="alert-bar">&#9888;&nbsp; THRESHOLD EXCEEDED — CHECK SYSTEM</div>

  <div class="grid">

    <!-- Temperature -->
    <div class="card" id="card-temp">
      <div class="lbl"><span class="lbl-dot"></span>Temperature</div>
      <div class="bigval"><span id="temp">--</span><span class="u">°C</span></div>
      <div class="gtrack"><div class="gfill" id="gtemp" style="width:0%"></div></div>
      <div class="gmeta"><span>0</span><span>THR 40°C</span><span>80°C</span></div>
      <div class="spark">
        <canvas id="sk-temp" height="46"></canvas>
        <div class="spark-lbl"><span>60s ago</span><span>now</span></div>
      </div>
    </div>

    <!-- Humidity -->
    <div class="card c3">
      <div class="lbl"><span class="lbl-dot"></span>Humidity</div>
      <div class="bigval"><span id="hum">--</span><span class="u">%RH</span></div>
      <div class="gtrack"><div class="gfill" id="ghum" style="width:0%;background:var(--c3)"></div></div>
      <div class="gmeta"><span>0%</span><span></span><span>100%</span></div>
    </div>

    <!-- Voltage -->
    <div class="card c2">
      <div class="lbl"><span class="lbl-dot"></span>AC Voltage (RMS)</div>
      <div class="vrow">
        <div>
          <div class="bigval"><span id="volt">--</span><span class="u">V</span></div>
          <div class="gtrack"><div class="gfill" id="gvolt" style="width:0%;background:var(--c2)"></div></div>
          <div class="gmeta"><span>0V</span><span>THR 250V</span><span>300V</span></div>
        </div>
        <svg class="wave-svg" viewBox="0 0 80 34" fill="none">
          <path d="M0 17 Q10 1 20 17 Q30 33 40 17 Q50 1 60 17 Q70 33 80 17"
                stroke="#ff6b35" stroke-width="2" fill="none">
            <animate attributeName="stroke-dasharray" values="0,160;160,0" dur="2s" repeatCount="indefinite"/>
          </path>
        </svg>
      </div>
      <div class="clip-warn" id="clip-warn">⚠ SIGNAL CLIPPING — reduce pot gain</div>
      <div class="spark" style="margin-top:10px">
        <canvas id="sk-volt" height="46"></canvas>
        <div class="spark-lbl"><span>60s ago</span><span>now</span></div>
      </div>
    </div>

    <!-- Accelerometer -->
    <div class="card cw">
      <div class="lbl"><span class="lbl-dot"></span>Accelerometer <em style="font-style:normal;color:var(--dim);margin-left:4px">m/s²</em></div>
      <div class="imu">
        <div class="imu-cell"><div class="ax">X</div><div class="vl" id="aX">--</div></div>
        <div class="imu-cell"><div class="ax">Y</div><div class="vl" id="aY">--</div></div>
        <div class="imu-cell"><div class="ax">Z</div><div class="vl" id="aZ">--</div></div>
      </div>
      <div class="gtrack" style="margin-top:10px"><div class="gfill" id="gmag" style="width:0%;background:var(--warn)"></div></div>
      <div class="gmeta"><span>Magnitude</span><span id="mag-val">-- m/s²</span></div>
    </div>

    <!-- Gyroscope -->
    <div class="card">
      <div class="lbl"><span class="lbl-dot"></span>Gyroscope <em style="font-style:normal;color:var(--dim);margin-left:4px">rad/s</em></div>
      <div class="imu">
        <div class="imu-cell"><div class="ax">X</div><div class="vl" id="gX">--</div></div>
        <div class="imu-cell"><div class="ax">Y</div><div class="vl" id="gY">--</div></div>
        <div class="imu-cell"><div class="ax">Z</div><div class="vl" id="gZ">--</div></div>
      </div>
    </div>

  </div>
</main>
<footer>INDUSTRACK v3 &nbsp;|&nbsp; ESP8266 · DHT11 · ZMPT101B · MPU6050 &nbsp;|&nbsp; SSE LIVE PUSH</footer>

<script>
// ── sparkline ─────────────────────────────────────────────────────────────────
const N = 30;
const hist = { temp:[], volt:[] };
function push(k,v){ hist[k].push(v); if(hist[k].length>N) hist[k].shift(); }

function spark(id, data, color, lo, hi){
  const c = document.getElementById(id); if(!c) return;
  const W = c.offsetWidth || c.parentElement.clientWidth, H = 46;
  c.width=W; c.height=H;
  const ctx=c.getContext('2d');
  ctx.clearRect(0,0,W,H);
  if(data.length<2) return;
  const rng = hi-lo||1;
  const pts = data.map((v,i)=>({
    x:(i/(N-1))*W,
    y:H - ((v-lo)/rng)*H*.84 - H*.08
  }));
  const g=ctx.createLinearGradient(0,0,0,H);
  g.addColorStop(0,color+'44'); g.addColorStop(1,color+'00');
  ctx.beginPath(); ctx.moveTo(pts[0].x,H);
  pts.forEach(p=>ctx.lineTo(p.x,p.y));
  ctx.lineTo(pts[pts.length-1].x,H); ctx.closePath();
  ctx.fillStyle=g; ctx.fill();
  ctx.beginPath(); ctx.moveTo(pts[0].x,pts[0].y);
  for(let i=1;i<pts.length;i++){
    const mx=(pts[i-1].x+pts[i].x)/2;
    ctx.bezierCurveTo(mx,pts[i-1].y,mx,pts[i].y,pts[i].x,pts[i].y);
  }
  ctx.strokeStyle=color; ctx.lineWidth=1.5; ctx.stroke();
}

// ── gauge ─────────────────────────────────────────────────────────────────────
function gauge(id, pct, thr=75){
  const el=document.getElementById(id); if(!el) return;
  el.style.width=Math.min(pct,100)+'%';
  el.classList.toggle('w', pct>thr && pct<=90);
  el.classList.toggle('d', pct>90);
}

// ── clock ─────────────────────────────────────────────────────────────────────
function tick(){
  const n=new Date();
  document.getElementById('clock').textContent=
    [n.getHours(),n.getMinutes(),n.getSeconds()].map(x=>String(x).padStart(2,'0')).join(':');
}
setInterval(tick,1000); tick();

// ── SSE connection ────────────────────────────────────────────────────────────
// Server-Sent Events: the ESP8266 *pushes* data; browser never polls.
// This is far more reliable on ESP8266 than fetch() polling.
const dot   = document.getElementById('conn-dot');
const clbl  = document.getElementById('conn-label');
let   sse   = null;
let   reconnTimer = null;

function connect(){
  if(sse){ sse.close(); sse=null; }
  sse = new EventSource('/events');

  sse.onopen = ()=>{
    dot.className='conn-dot live';
    clbl.textContent='LIVE';
    clbl.style.color='var(--c3)';
    clearTimeout(reconnTimer);
  };

  sse.onerror = ()=>{
    dot.className='conn-dot dead';
    clbl.textContent='RECONNECTING…';
    clbl.style.color='var(--danger)';
    sse.close(); sse=null;
    // retry after 3s
    reconnTimer = setTimeout(connect, 3000);
  };

  // The ESP sends: event: "sensor"  data: "{...json...}"
  sse.addEventListener('sensor', e=>{
    try{
      const d = JSON.parse(e.data);

      document.getElementById('temp').textContent = d.t.toFixed(1);
      gauge('gtemp', (d.t/80)*100, (40/80)*100);
      push('temp', d.t);
      spark('sk-temp', hist.temp, '#00e5ff', 0, 80);

      document.getElementById('hum').textContent = d.h.toFixed(1);
      gauge('ghum', d.h, 80);

      document.getElementById('volt').textContent = d.v.toFixed(1);
      gauge('gvolt', (d.v/300)*100, (250/300)*100);
      push('volt', d.v);
      spark('sk-volt', hist.volt, '#ff6b35', 150, 300);
      document.getElementById('clip-warn').classList.toggle('on', !!d.cl);

      document.getElementById('aX').textContent = d.ax.toFixed(2);
      document.getElementById('aY').textContent = d.ay.toFixed(2);
      document.getElementById('aZ').textContent = d.az.toFixed(2);
      const mag = Math.sqrt(d.ax**2+d.ay**2+d.az**2);
      document.getElementById('mag-val').textContent = mag.toFixed(2)+' m/s²';
      gauge('gmag', (mag/20)*100, (10/20)*100);

      document.getElementById('gX').textContent = d.gx.toFixed(3);
      document.getElementById('gY').textContent = d.gy.toFixed(3);
      document.getElementById('gZ').textContent = d.gz.toFixed(3);

      const alerting = d.t>40 || d.v>250 || mag>10;
      document.getElementById('alert-bar').classList.toggle('on', alerting);
      document.getElementById('card-temp').classList.toggle('alert-on', d.t>40);
    } catch(ex){ console.warn('parse err', ex); }
  });
}

connect();
</script>
</body>
</html>
)rawliteral";

// ── Helpers ───────────────────────────────────────────────────────────────────

// Build the JSON payload (short key names to save RAM)
String buildJSON() {
  String j = "{";
  j += "\"t\":"  + String(gTemp,1)  + ",";
  j += "\"h\":"  + String(gHum,1)   + ",";
  j += "\"v\":"  + String(gVolt,1)  + ",";
  j += "\"cl\":" + String(gClip?1:0)+ ",";
  j += "\"ax\":" + String(gAX,3)    + ",";
  j += "\"ay\":" + String(gAY,3)    + ",";
  j += "\"az\":" + String(gAZ,3)    + ",";
  j += "\"gx\":" + String(gGX,4)    + ",";
  j += "\"gy\":" + String(gGY,4)    + ",";
  j += "\"gz\":" + String(gGZ,4)    + "}";
  return j;
}

// Voltage RMS — yield() between batches so WiFi stack gets CPU time
float measureVoltageRMS() {
  double sumSq = 0.0;
  int minR = 1023, maxR = 0;

  for (int i = 0; i < NUM_SAMPLES; i++) {
    int raw = analogRead(ZMPT_PIN);
    if (raw < minR) minR = raw;
    if (raw > maxR) maxR = raw;
    double c = (double)raw - OFFSET;
    sumSq += c * c;
    delayMicroseconds(190);
    if (i % 10 == 9) yield();   // let WiFi/TCP breathe
  }

  gClip = (maxR >= 1010 || minR <= 10);
  double rmsRaw = sqrt(sumSq / NUM_SAMPLES);

  // rmsRaw is in ADC counts (0–1023 = 0–1.0V on ESP8266)
  float vpin = (float)rmsRaw / 1023.0;  // volts at ADC pin
  float vac  = vpin * CALIB_FACTOR;

  Serial.printf("ZMPT range=%d-%d  rmsRaw=%.3f  vpin_rms=%.1fmV  AC=%.1fV%s\n",
    minR, maxR, rmsRaw, vpin*1000, vac, gClip?" [CLIP!]":"");

  return vac;
}

// ── Setup ─────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(100);
  Serial.printf("\n\n=== IndusTrack v3 === NUM_SAMPLES=%d\n", NUM_SAMPLES);

  dht.begin();
  Wire.begin();
  Wire.setClock(100000);   // 100kHz I2C — more stable on ESP8266 than 400kHz

  if (!mpu.begin()) { Serial.println("MPU6050 FAIL"); while(1) delay(10); }
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_5_HZ);

  lcd.init(); lcd.backlight();
  lcd.print("IndusTrack v3");

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  // ── DC offset calibration (no AC connected yet) ──
  Serial.println("Calibrating ZMPT offset... (keep AC disconnected for 2s)");
  lcd.setCursor(0,1); lcd.print("Calibrating...");
  double sumOff = 0;
  const int CAL_N = 2000;
  for (int i = 0; i < CAL_N; i++) {
    sumOff += analogRead(ZMPT_PIN);
    delayMicroseconds(200);
    if (i % 100 == 99) yield();
  }
  OFFSET = sumOff / CAL_N;
  Serial.printf("OFFSET = %.2f\n", OFFSET);

  // ── WiFi ──
  lcd.clear(); lcd.print("WiFi...");
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  for (int i=0; i<30 && WiFi.status()!=WL_CONNECTED; i++) {
    delay(1000); Serial.print(".");
  }
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("\nWiFi FAILED");
    lcd.setCursor(0,1); lcd.print("WiFi FAILED");
  } else {
    Serial.println("\nWiFi: " + WiFi.localIP().toString());
    lcd.clear(); lcd.print(WiFi.localIP().toString());
  }

  // ── Routes ──
  // Serve the dashboard HTML
  server.on("/", HTTP_GET, [](AsyncWebServerRequest* req){
    req->send_P(200, "text/html", index_html);
  });

  // SSE endpoint — browser connects once, we push events forever
  events.onConnect([](AsyncEventSourceClient* client){
    Serial.println("SSE client connected");
    // Send current data immediately on connect so page isn't blank
    client->send(buildJSON().c_str(), "sensor", millis(), 0);
  });
  server.addHandler(&events);

  server.begin();
  Serial.println("Server started");
  lcd.setCursor(0,1); lcd.print("Ready");
}

// ── Loop ──────────────────────────────────────────────────────────────────────
// We stagger sensor reads: one sensor per 600ms step.
// This means loop() is never blocked for more than ~40ms at a time (voltage step),
// and the WiFi stack gets CPU time between every step.
void loop() {
  unsigned long now = millis();
  if (now - stepMillis < (unsigned long)STEP_INTERVAL) return;
  stepMillis = now;

  switch (sensorStep) {

    case STEP_DHT: {
      float t = dht.readTemperature();
      float h = dht.readHumidity();
      if (!isnan(t)) gTemp = t;
      if (!isnan(h)) gHum  = h;
      else Serial.println("DHT err");
      break;
    }

    case STEP_MPU: {
      sensors_event_t a, g, tmp;
      mpu.getEvent(&a, &g, &tmp);
      gAX=a.acceleration.x; gAY=a.acceleration.y; gAZ=a.acceleration.z;
      gGX=g.gyro.x;          gGY=g.gyro.y;          gGZ=g.gyro.z;
      break;
    }

    case STEP_VOLT: {
      gVolt = measureVoltageRMS();
      break;
    }

    case STEP_SEND: {
      // Push latest data to all connected SSE clients
      String payload = buildJSON();
      events.send(payload.c_str(), "sensor", millis());

      // LCD
      lcd.clear();
      lcd.setCursor(0,0); lcd.print("T:" + String(gTemp,1) + "C H:" + String(gHum,0) + "%");
      lcd.setCursor(0,1); lcd.print("V:" + String(gVolt,0) + "V Ax:" + String(gAX,1));

      // Buzzer
      float mag = sqrt(gAX*gAX + gAY*gAY + gAZ*gAZ);
      bool alert = (gTemp > TEMP_THRESHOLD) ||
                   (gVolt > VOLT_THRESHOLD) ||
                   (mag   > ACCEL_THRESHOLD);
      digitalWrite(BUZZER_PIN, alert ? HIGH : LOW);

      Serial.printf("T=%.1f H=%.1f V=%.1f Ax=%.2f Ay=%.2f Az=%.2f\n",
        (float)gTemp,(float)gHum,(float)gVolt,(float)gAX,(float)gAY,(float)gAZ);
      break;
    }
  }

  sensorStep = (sensorStep + 1) % STEP_COUNT;
}
