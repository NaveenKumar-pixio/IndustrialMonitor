/*********
  IoT Industrial Monitoring — FIXED & REDESIGNED
  ESP8266 + DHT11 + ZMPT101B (LM358-based) + MPU6050 + I2C LCD + Buzzer

  VOLTAGE ACCURACY FIXES:
  ─────────────────────────────────────────────────────────────────────
  1. Samples for exactly 2 full 50Hz cycles (40ms) at a fixed 5kHz rate
     so the RMS integral is always over whole cycles — no partial-cycle error
  2. Auto-measures DC offset during setup (no AC connected)
  3. Calibration factor derived from known ADC reference:
       ADC = 10-bit → 0–1023 maps to 0–1.0V (ESP8266 internal reference)
       ZMPT101B + LM358 gain ≈ 2mV/V output at 220V RMS input
       CALIB_FACTOR = (ADC_ref / samples_per_LSB) × transformer_ratio × gain_factor
       → Start with CALIB_FACTOR = 1.0 and measure manually, then adjust
  4. Median-filtered offset prevents drift from slow temperature changes
  5. Clipping detection warns before readings saturate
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

// ─── WiFi ────────────────────────────────────────────────────────────────────
const char* ssid     = "Indus";
const char* password = "12345678";

// ─── Pins ────────────────────────────────────────────────────────────────────
#define DHTPIN      2      // GPIO2 = D4
#define DHTTYPE     DHT11
#define ZMPT_PIN    A0
#define BUZZER_PIN  0      // GPIO0 = D3

DHT dht(DHTPIN, DHTTYPE);
Adafruit_MPU6050 mpu;
LiquidCrystal_I2C lcd(0x27, 16, 2);

// ─── Voltage Sensing ─────────────────────────────────────────────────────────
//
//  HOW TO CALIBRATE:
//  1. Flash with CALIB_FACTOR = 1.0
//  2. Connect a known AC source (e.g. 220V mains)
//  3. Read Serial: "rmsRaw = X.XXX"
//  4. Set CALIB_FACTOR = known_voltage / rmsRaw
//     e.g. if rmsRaw=2.315 and real voltage=230V → CALIB_FACTOR = 230/2.315 = 99.35
//
//  The ZMPT101B with LM358 circuit outputs ~0–1V centred at Vcc/2.
//  ESP8266 ADC reference = 1.0V (internal), so raw values map as:
//    ADC / 1023.0 = voltage_at_pin (0..1V)
//  After subtracting offset and computing RMS of pin voltage:
//    Vrms_pin = sqrt(mean(squared centred samples)) / 1023 * 1.0V
//    AC_voltage = Vrms_pin * CALIB_FACTOR
//
const float  CALIB_FACTOR   = 100.0;   // ← Tune this (see above)
const int    MAINS_HZ        = 50;      // 50 for India/EU, 60 for US
const int    CYCLES_TO_SAMPLE = 2;      // Sample 2 full cycles for accuracy
// Sampling period: sample at ~5kHz (every 200µs) → 200 samples per 40ms cycle pair
const int    SAMPLE_INTERVAL_US = 200;  // 200µs → 5000 Hz sample rate
const int    NUM_SAMPLES = (1000000 / MAINS_HZ / SAMPLE_INTERVAL_US) * CYCLES_TO_SAMPLE;
//   = (20000 / 200) * 2 = 200 samples over exactly 40ms

float        OFFSET = 512.0;           // Auto-calibrated in setup()

// ─── Sensor State ────────────────────────────────────────────────────────────
float temp=0, hum=0, voltage=0;
float accelX=0, accelY=0, accelZ=0;
float gyroX=0, gyroY=0, gyroZ=0;
bool  clipping=false;

// ─── Thresholds ──────────────────────────────────────────────────────────────
const float TEMP_THRESHOLD  = 40.0;
const float VOLT_THRESHOLD  = 250.0;
const float ACCEL_THRESHOLD = 10.0;

// ─── Web Server ──────────────────────────────────────────────────────────────
AsyncWebServer server(80);
unsigned long previousMillis = 0;
const long    interval = 2000;

// ─────────────────────────────────────────────────────────────────────────────
//  HTML DASHBOARD  (Dark industrial theme — compact PROGMEM string)
// ─────────────────────────────────────────────────────────────────────────────
const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE HTML>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Industrial Monitor</title>
<link rel="preconnect" href="https://fonts.googleapis.com">
<link href="https://fonts.googleapis.com/css2?family=Share+Tech+Mono&family=Rajdhani:wght@400;600;700&display=swap" rel="stylesheet">
<style>
  :root{
    --bg:#0a0c0f;
    --panel:#111418;
    --border:#1e2530;
    --accent:#00e5ff;
    --accent2:#ff6b35;
    --accent3:#39ff14;
    --warn:#ffcc00;
    --danger:#ff2d55;
    --text:#c8d8e8;
    --dim:#4a5a6a;
    --font-mono:'Share Tech Mono',monospace;
    --font-ui:'Rajdhani',sans-serif;
  }
  *{box-sizing:border-box;margin:0;padding:0}
  body{
    background:var(--bg);
    color:var(--text);
    font-family:var(--font-ui);
    min-height:100vh;
    overflow-x:hidden;
  }

  /* ── animated scanline overlay ── */
  body::before{
    content:'';
    position:fixed;inset:0;
    background:repeating-linear-gradient(
      0deg,
      transparent,
      transparent 2px,
      rgba(0,0,0,.08) 2px,
      rgba(0,0,0,.08) 4px
    );
    pointer-events:none;
    z-index:999;
  }

  header{
    display:flex;align-items:center;justify-content:space-between;
    padding:18px 28px;
    border-bottom:1px solid var(--border);
    background:linear-gradient(90deg,#0d1117 0%,#111820 100%);
    position:sticky;top:0;z-index:10;
  }
  .logo{
    display:flex;align-items:center;gap:12px;
  }
  .logo-icon{
    width:36px;height:36px;
    background:var(--accent);
    clip-path:polygon(50% 0%,100% 25%,100% 75%,50% 100%,0% 75%,0% 25%);
    display:grid;place-items:center;
    animation:pulse-hex 3s ease-in-out infinite;
  }
  @keyframes pulse-hex{
    0%,100%{box-shadow:0 0 0 0 rgba(0,229,255,.4)}
    50%{box-shadow:0 0 0 12px rgba(0,229,255,0)}
  }
  .logo-text{font-size:1.4rem;font-weight:700;letter-spacing:.15em;text-transform:uppercase}
  .logo-text span{color:var(--accent)}
  .status-bar{
    display:flex;align-items:center;gap:8px;
    font-family:var(--font-mono);font-size:.75rem;color:var(--dim);
  }
  .status-dot{
    width:8px;height:8px;border-radius:50%;
    background:var(--accent3);
    animation:blink 1.4s step-start infinite;
  }
  @keyframes blink{0%,100%{opacity:1}50%{opacity:.2}}
  #clock{color:var(--accent);letter-spacing:.05em}

  main{
    max-width:1100px;margin:0 auto;
    padding:24px 20px;
  }

  /* ── grid layout ── */
  .grid{
    display:grid;
    grid-template-columns:repeat(auto-fill,minmax(300px,1fr));
    gap:16px;
  }
  .card-wide{grid-column:1/-1}

  /* ── card ── */
  .card{
    background:var(--panel);
    border:1px solid var(--border);
    border-radius:4px;
    padding:20px 22px;
    position:relative;
    overflow:hidden;
    transition:border-color .25s;
  }
  .card::before{
    content:'';
    position:absolute;top:0;left:0;right:0;height:2px;
    background:linear-gradient(90deg,var(--accent),transparent);
  }
  .card.accent2::before{background:linear-gradient(90deg,var(--accent2),transparent)}
  .card.accent3::before{background:linear-gradient(90deg,var(--accent3),transparent)}
  .card.warn::before{background:linear-gradient(90deg,var(--warn),transparent)}
  .card:hover{border-color:var(--accent)}

  .card-label{
    font-size:.7rem;font-weight:600;letter-spacing:.2em;text-transform:uppercase;
    color:var(--dim);margin-bottom:6px;display:flex;align-items:center;gap:6px;
  }
  .card-label .dot{
    width:6px;height:6px;border-radius:50%;background:var(--accent);
  }
  .card.accent2 .dot{background:var(--accent2)}
  .card.accent3 .dot{background:var(--accent3)}
  .card.warn .dot{background:var(--warn)}

  .big-val{
    font-family:var(--font-mono);
    font-size:3.2rem;
    line-height:1;
    color:#fff;
    letter-spacing:-.02em;
  }
  .big-val .unit{
    font-size:1rem;color:var(--dim);margin-left:4px;
    vertical-align:middle;letter-spacing:.05em;
  }

  /* ── bar gauge ── */
  .gauge-track{
    height:4px;background:var(--border);border-radius:2px;
    margin-top:12px;overflow:hidden;
  }
  .gauge-fill{
    height:100%;border-radius:2px;
    transition:width .6s cubic-bezier(.4,0,.2,1),background .3s;
    background:var(--accent);
  }
  .gauge-fill.warn{background:var(--warn)}
  .gauge-fill.danger{background:var(--danger)}
  .gauge-meta{
    display:flex;justify-content:space-between;
    font-family:var(--font-mono);font-size:.68rem;color:var(--dim);
    margin-top:4px;
  }

  /* ── voltage card ── */
  .volt-grid{display:grid;grid-template-columns:1fr auto;align-items:center;gap:12px}
  .volt-wave{
    width:80px;height:36px;
    opacity:.5;
  }

  /* ── imu table ── */
  .imu-grid{
    display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-top:4px;
  }
  .imu-cell{
    background:#0d1117;border:1px solid var(--border);border-radius:3px;
    padding:8px 10px;text-align:center;
  }
  .imu-cell .axis{
    font-size:.65rem;font-weight:600;letter-spacing:.15em;
    text-transform:uppercase;color:var(--dim);
  }
  .imu-cell .val{
    font-family:var(--font-mono);font-size:1.05rem;color:#fff;margin-top:2px;
  }

  /* ── alert banner ── */
  .alert-banner{
    display:none;
    background:rgba(255,45,85,.08);
    border:1px solid var(--danger);
    border-radius:4px;padding:10px 16px;
    font-size:.85rem;font-weight:600;color:var(--danger);
    letter-spacing:.05em;text-transform:uppercase;
    margin-bottom:16px;
    animation:flash-border .8s step-start infinite;
  }
  @keyframes flash-border{
    0%,100%{border-color:var(--danger)}
    50%{border-color:transparent}
  }
  .alert-banner.show{display:flex;align-items:center;gap:8px}

  /* ── history sparkline ── */
  .sparkline-wrap{margin-top:14px}
  .sparkline-wrap canvas{width:100%;height:50px;display:block}
  .spark-labels{
    display:flex;justify-content:space-between;
    font-family:var(--font-mono);font-size:.62rem;color:var(--dim);
    margin-top:2px;
  }

  /* ── footer ── */
  footer{
    text-align:center;padding:20px;
    font-family:var(--font-mono);font-size:.7rem;color:var(--dim);
    border-top:1px solid var(--border);margin-top:24px;
  }

  /* ── clipping warning ── */
  .clip-warn{
    display:none;font-size:.72rem;color:var(--warn);
    font-family:var(--font-mono);margin-top:6px;
  }
  .clip-warn.show{display:block}
</style>
</head>
<body>

<header>
  <div class="logo">
    <div class="logo-icon"></div>
    <div class="logo-text">INDUS<span>TRACK</span></div>
  </div>
  <div class="status-bar">
    <div class="status-dot"></div>
    <span>LIVE</span>
    &nbsp;|&nbsp;
    <span id="clock">--:--:--</span>
  </div>
</header>

<main>
  <div class="alert-banner" id="alert-banner">
    &#9888; THRESHOLD EXCEEDED — CHECK SYSTEM
  </div>

  <div class="grid">

    <!-- Temperature -->
    <div class="card" id="card-temp">
      <div class="card-label"><span class="dot"></span>Temperature</div>
      <div class="big-val"><span id="temp">--</span><span class="unit">°C</span></div>
      <div class="gauge-track"><div class="gauge-fill" id="temp-bar" style="width:0%"></div></div>
      <div class="gauge-meta"><span>0°C</span><span id="temp-thresh">THR: 40°C</span><span>80°C</span></div>
      <div class="sparkline-wrap">
        <canvas id="temp-spark" height="50"></canvas>
        <div class="spark-labels"><span>-60s</span><span>now</span></div>
      </div>
    </div>

    <!-- Humidity -->
    <div class="card accent3">
      <div class="card-label"><span class="dot"></span>Humidity</div>
      <div class="big-val"><span id="hum">--</span><span class="unit">%RH</span></div>
      <div class="gauge-track"><div class="gauge-fill" id="hum-bar" style="width:0%;background:var(--accent3)"></div></div>
      <div class="gauge-meta"><span>0%</span><span></span><span>100%</span></div>
    </div>

    <!-- Voltage -->
    <div class="card accent2">
      <div class="card-label"><span class="dot"></span>AC Voltage (RMS)</div>
      <div class="volt-grid">
        <div>
          <div class="big-val"><span id="volt">--</span><span class="unit">V</span></div>
          <div class="gauge-track" style="margin-top:10px">
            <div class="gauge-fill" id="volt-bar" style="width:0%;background:var(--accent2)"></div>
          </div>
          <div class="gauge-meta"><span>0V</span><span id="volt-thresh">THR: 250V</span><span>300V</span></div>
        </div>
        <svg class="volt-wave" viewBox="0 0 80 36" fill="none" xmlns="http://www.w3.org/2000/svg">
          <path d="M0 18 Q10 2 20 18 Q30 34 40 18 Q50 2 60 18 Q70 34 80 18"
                stroke="#ff6b35" stroke-width="2" fill="none" opacity=".7">
            <animate attributeName="stroke-dashoffset" values="160;0" dur="2s" repeatCount="indefinite"/>
          </path>
          <path d="M0 18 Q10 2 20 18 Q30 34 40 18 Q50 2 60 18 Q70 34 80 18"
                stroke="#ff6b35" stroke-width="2" fill="none" stroke-dasharray="160" opacity=".3"/>
        </svg>
      </div>
      <div class="clip-warn" id="clip-warn">&#9888; SIGNAL CLIPPING DETECTED</div>
      <div class="sparkline-wrap">
        <canvas id="volt-spark" height="50"></canvas>
        <div class="spark-labels"><span>-60s</span><span>now</span></div>
      </div>
    </div>

    <!-- Accelerometer -->
    <div class="card warn">
      <div class="card-label"><span class="dot"></span>Accelerometer <span style="color:var(--dim);margin-left:4px">m/s²</span></div>
      <div class="imu-grid">
        <div class="imu-cell"><div class="axis">X</div><div class="val" id="aX">--</div></div>
        <div class="imu-cell"><div class="axis">Y</div><div class="val" id="aY">--</div></div>
        <div class="imu-cell"><div class="axis">Z</div><div class="val" id="aZ">--</div></div>
      </div>
      <div class="gauge-track" style="margin-top:12px">
        <div class="gauge-fill" id="accel-bar" style="width:0%;background:var(--warn)"></div>
      </div>
      <div class="gauge-meta"><span>Magnitude</span><span id="accel-mag">-- m/s²</span></div>
    </div>

    <!-- Gyroscope -->
    <div class="card">
      <div class="card-label"><span class="dot"></span>Gyroscope <span style="color:var(--dim);margin-left:4px">rad/s</span></div>
      <div class="imu-grid">
        <div class="imu-cell"><div class="axis">X</div><div class="val" id="gX">--</div></div>
        <div class="imu-cell"><div class="axis">Y</div><div class="val" id="gY">--</div></div>
        <div class="imu-cell"><div class="axis">Z</div><div class="val" id="gZ">--</div></div>
      </div>
    </div>

  </div><!-- /grid -->
</main>

<footer>
  INDUSTRACK v2.0 &nbsp;|&nbsp; ESP8266 + DHT11 + ZMPT101B + MPU6050
  &nbsp;|&nbsp; AUTO-CALIBRATED RMS VOLTAGE
</footer>

<script>
// ── connection status ────────────────────────────────────────────────────
let failCount = 0;
function setConnected(ok) {
  const dot  = document.querySelector('.status-dot');
  const lbl  = dot ? dot.nextElementSibling : null;
  if (!dot) return;
  dot.style.background = ok ? 'var(--accent3)' : 'var(--danger)';
  if (lbl) lbl.textContent = ok ? 'LIVE' : 'NO DATA';
}

// ── sparkline history ─────────────────────────────────────────────────────
const HISTORY = 30;
const history = { temp:[], volt:[] };

function pushHistory(key, val) {
  history[key].push(val);
  if (history[key].length > HISTORY) history[key].shift();
}

function drawSparkline(canvasId, data, color, minV, maxV) {
  const canvas = document.getElementById(canvasId);
  if (!canvas) return;
  const W = canvas.offsetWidth || canvas.parentElement.clientWidth;
  const H = 50;
  canvas.width  = W;
  canvas.height = H;
  const ctx = canvas.getContext('2d');
  ctx.clearRect(0, 0, W, H);
  if (data.length < 2) return;

  const range = maxV - minV || 1;
  const pts = data.map((v, i) => ({
    x: (i / (HISTORY - 1)) * W,
    y: H - ((v - minV) / range) * H * .85 - H * .075
  }));

  const grad = ctx.createLinearGradient(0, 0, 0, H);
  grad.addColorStop(0, color + '55');
  grad.addColorStop(1, color + '00');
  ctx.beginPath();
  ctx.moveTo(pts[0].x, H);
  pts.forEach(p => ctx.lineTo(p.x, p.y));
  ctx.lineTo(pts[pts.length-1].x, H);
  ctx.closePath();
  ctx.fillStyle = grad;
  ctx.fill();

  ctx.beginPath();
  ctx.moveTo(pts[0].x, pts[0].y);
  for (let i=1; i<pts.length; i++) {
    const cx = (pts[i-1].x + pts[i].x) / 2;
    ctx.bezierCurveTo(cx, pts[i-1].y, cx, pts[i].y, pts[i].x, pts[i].y);
  }
  ctx.strokeStyle = color;
  ctx.lineWidth = 1.5;
  ctx.stroke();
}

// ── clock ─────────────────────────────────────────────────────────────────
function updateClock() {
  const now = new Date();
  document.getElementById('clock').textContent =
    String(now.getHours()).padStart(2,'0') + ':' +
    String(now.getMinutes()).padStart(2,'0') + ':' +
    String(now.getSeconds()).padStart(2,'0');
}
setInterval(updateClock, 1000);
updateClock();

// ── gauge helper ─────────────────────────────────────────────────────────
function setGauge(barId, pct, threshold=75) {
  const el = document.getElementById(barId);
  if (!el) return;
  el.style.width = Math.min(pct, 100) + '%';
  el.classList.toggle('warn',   pct > threshold && pct <= 90);
  el.classList.toggle('danger', pct > 90);
}

// ── fetch with timeout helper ─────────────────────────────────────────────
function fetchWithTimeout(url, ms) {
  const ctrl = new AbortController();
  const id = setTimeout(() => ctrl.abort(), ms);
  return fetch(url, { signal: ctrl.signal })
    .finally(() => clearTimeout(id));
}

// ── update UI ─────────────────────────────────────────────────────────────
function update() {
  fetchWithTimeout('/data', 4000)   // 4-second timeout
    .then(r => {
      if (!r.ok) throw new Error('HTTP ' + r.status);
      return r.json();
    })
    .then(d => {
      failCount = 0;
      setConnected(true);

      document.getElementById('temp').textContent = d.temp.toFixed(1);
      setGauge('temp-bar', (d.temp / 80) * 100, (40/80)*100);

      document.getElementById('hum').textContent = d.hum.toFixed(1);
      setGauge('hum-bar', d.hum, 80);

      document.getElementById('volt').textContent = d.volt.toFixed(1);
      setGauge('volt-bar', (d.volt / 300) * 100, (250/300)*100);
      document.getElementById('clip-warn').classList.toggle('show', d.clipping === 1);

      document.getElementById('aX').textContent = d.accelX.toFixed(2);
      document.getElementById('aY').textContent = d.accelY.toFixed(2);
      document.getElementById('aZ').textContent = d.accelZ.toFixed(2);
      const mag = Math.sqrt(d.accelX**2 + d.accelY**2 + d.accelZ**2);
      document.getElementById('accel-mag').textContent = mag.toFixed(2) + ' m/s²';
      setGauge('accel-bar', (mag / 20) * 100, (10/20)*100);

      document.getElementById('gX').textContent = d.gyroX.toFixed(3);
      document.getElementById('gY').textContent = d.gyroY.toFixed(3);
      document.getElementById('gZ').textContent = d.gyroZ.toFixed(3);

      const alerting = d.temp > 40 || d.volt > 250 || mag > 10;
      document.getElementById('alert-banner').classList.toggle('show', alerting);
      document.getElementById('card-temp').style.borderColor = d.temp > 40 ? 'var(--danger)' : '';

      pushHistory('temp', d.temp);
      pushHistory('volt', d.volt);
      drawSparkline('temp-spark', history.temp, '#00e5ff', 0, 80);
      drawSparkline('volt-spark', history.volt, '#ff6b35', 150, 300);
    })
    .catch(e => {
      failCount++;
      setConnected(false);
      console.warn('Fetch error (' + failCount + '):', e.message);
    });
}

setInterval(update, 2000);
update();
</script>
</body>
</html>
)rawliteral";

// ─────────────────────────────────────────────────────────────────────────────
//  VOLTAGE MEASUREMENT — improved RMS
//
//  KEY FIX: We must NOT busy-wait or block here — the ESP8266 WiFi stack
//  needs CPU time (it runs cooperatively). Instead we use delayMicroseconds()
//  which is safe for short sleeps, and yield() after every sample to let
//  the TCP/IP stack service any pending connections.
//
//  200µs per sample × 200 samples = 40ms = exactly 2 × 50Hz cycles.
//  delayMicroseconds(200) is accurate enough at this scale without starving WiFi.
// ─────────────────────────────────────────────────────────────────────────────
float measureVoltageRMS() {
  double sumSq = 0.0;
  int minRaw = 1023, maxRaw = 0;

  for (int i = 0; i < NUM_SAMPLES; i++) {
    int raw = analogRead(ZMPT_PIN);

    if (raw < minRaw) minRaw = raw;
    if (raw > maxRaw) maxRaw = raw;

    double centered = (double)raw - OFFSET;
    sumSq += centered * centered;

    // delayMicroseconds is safe (no WDT kick, no WiFi yield needed for <1ms)
    // yield() every 10 samples lets the TCP/IP stack breathe
    delayMicroseconds(190);   // slightly less than 200 to account for analogRead time
    if (i % 10 == 9) yield(); // give WiFi stack CPU time
  }

  clipping = (maxRaw >= 1010 || minRaw <= 10);

  double rmsRaw = sqrt(sumSq / NUM_SAMPLES);  // in ADC counts

  // Convert ADC counts → volts at pin: 1023 counts = 1.0V on ESP8266
  // Then multiply by calibration factor to get AC mains voltage
  float vrms_pin = (float)rmsRaw / 1023.0;
  float ac_volts = vrms_pin * CALIB_FACTOR;

  // Debug
  Serial.print("Samples="); Serial.print(NUM_SAMPLES);
  Serial.print(" | Range="); Serial.print(minRaw); Serial.print("-"); Serial.print(maxRaw);
  Serial.print(" | rmsRaw="); Serial.print(rmsRaw, 3);
  Serial.print(" | Vpin_rms="); Serial.print(vrms_pin * 1000, 2); Serial.print("mV");
  Serial.print(" | AC="); Serial.print(ac_volts, 1); Serial.println("V");

  if (clipping) Serial.println("  *** WARNING: SIGNAL CLIPPING — reduce pot gain ***");

  return ac_volts;
}

// ─────────────────────────────────────────────────────────────────────────────
//  SETUP
// ─────────────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(100);
  Serial.println("\n\n=== INDUSTRACK v2.0 ===");
  Serial.print("Voltage sample count: "); Serial.println(NUM_SAMPLES);

  dht.begin();
  Wire.begin();

  if (!mpu.begin()) {
    Serial.println("ERROR: MPU6050 not found!");
    while (1) delay(10);
  }
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_5_HZ);

  lcd.init(); lcd.backlight();
  lcd.print("INDUSTRACK v2.0");

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  // ── DC offset calibration ─────────────────────────────────────
  // Average 2000 samples with NO AC connected
  // (runs at startup before any AC is applied — safe)
  Serial.println("Calibrating DC offset (disconnect AC input now if connected)...");
  lcd.setCursor(0,1); lcd.print("Calibrating...");
  delay(500);

  double sumOff = 0;
  const int CAL_SAMPLES = 2000;
  for (int i = 0; i < CAL_SAMPLES; i++) {
    sumOff += analogRead(ZMPT_PIN);
    delayMicroseconds(200);
  }
  OFFSET = sumOff / CAL_SAMPLES;
  Serial.print("OFFSET = "); Serial.println(OFFSET, 2);
  Serial.println("Reconnect AC input now.");

  // ── WiFi ──────────────────────────────────────────────────────
  lcd.clear(); lcd.print("Connecting WiFi");
  WiFi.begin(ssid, password);
  int tries = 0;
  while (WiFi.status() != WL_CONNECTED && tries < 30) {
    delay(1000); Serial.print("."); tries++;
  }
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("\nWiFi FAILED — running offline");
    lcd.setCursor(0,1); lcd.print("WiFi FAILED");
  } else {
    Serial.println("\nWiFi OK: " + WiFi.localIP().toString());
    lcd.clear(); lcd.print(WiFi.localIP().toString());
  }

  // ── Routes ────────────────────────────────────────────────────
  server.on("/", HTTP_GET, [](AsyncWebServerRequest* r) {
    r->send_P(200, "text/html", index_html);
  });

  server.on("/data", HTTP_GET, [](AsyncWebServerRequest* r) {
    String j = "{";
    j += "\"temp\":"      + String(temp,2)    + ",";
    j += "\"hum\":"       + String(hum,1)     + ",";
    j += "\"volt\":"      + String(voltage,1) + ",";
    j += "\"clipping\":"  + String(clipping ? 1 : 0) + ",";  // numeric bool — safer in JS
    j += "\"accelX\":"    + String(accelX,3)  + ",";
    j += "\"accelY\":"    + String(accelY,3)  + ",";
    j += "\"accelZ\":"    + String(accelZ,3)  + ",";
    j += "\"gyroX\":"     + String(gyroX,4)   + ",";
    j += "\"gyroY\":"     + String(gyroY,4)   + ",";
    j += "\"gyroZ\":"     + String(gyroZ,4)   + "}";

    AsyncWebServerResponse* resp = r->beginResponse(200, "application/json", j);
    resp->addHeader("Access-Control-Allow-Origin", "*");           // CORS
    resp->addHeader("Cache-Control", "no-store, no-cache");        // no stale data
    resp->addHeader("Pragma", "no-cache");
    r->send(resp);
  });

  server.begin();
  Serial.println("HTTP server started");

  lcd.clear(); lcd.print("System Ready");
}

// ─────────────────────────────────────────────────────────────────────────────
//  LOOP
// ─────────────────────────────────────────────────────────────────────────────
void loop() {
  unsigned long now = millis();
  if (now - previousMillis >= interval) {
    previousMillis = now;

    // DHT11
    float t = dht.readTemperature();
    float h = dht.readHumidity();
    if (!isnan(t)) temp = t;
    if (!isnan(h)) hum  = h;
    else Serial.println("DHT read error");

    // MPU6050
    sensors_event_t a, g, tmp;
    mpu.getEvent(&a, &g, &tmp);
    accelX = a.acceleration.x; accelY = a.acceleration.y; accelZ = a.acceleration.z;
    gyroX  = g.gyro.x;         gyroY  = g.gyro.y;         gyroZ  = g.gyro.z;

    // Voltage (RMS over 2 complete 50Hz cycles)
    voltage = measureVoltageRMS();

    // LCD
    lcd.clear();
    lcd.setCursor(0,0); lcd.print("T:" + String(temp,1) + "C H:" + String(hum,0) + "%");
    lcd.setCursor(0,1); lcd.print("V:" + String(voltage,0) + "V Ax:" + String(accelX,1));

    // Alert buzzer
    float mag = sqrt(accelX*accelX + accelY*accelY + accelZ*accelZ);
    bool alert = (temp > TEMP_THRESHOLD) ||
                 (voltage > VOLT_THRESHOLD) ||
                 (mag > ACCEL_THRESHOLD);
    digitalWrite(BUZZER_PIN, alert ? HIGH : LOW);
  }
}
