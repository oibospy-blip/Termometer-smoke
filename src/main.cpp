/**
 * ESP32 DS18B20 + SH1106 OLED + softAP chart
 * ESP-side 15s history ring + /api/t includes hist[]
 * Chart: points + vertical 15min marks from boot
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <U8g2lib.h>

static const int PIN_ONEWIRE = 4;
static const int PIN_SDA = 21;
static const int PIN_SCL = 22;
static const int PIN_LED_DEVKIT = 2;
static const int PIN_LED_HUZZAH = 13;
static const int PIN_BRIGHT_PRIMARY = 27;  // dedicated: short GPIO27→GND (preferred)
static const int PIN_BRIGHT_BOOT = 0;      // DevKit BOOT (kept; may fight USB RTS)

static constexpr char AP_SSID[] = "Termometr";
static constexpr char AP_IP_STR[] = "192.168.4.1";
static constexpr uint32_t HIST_INTERVAL_MS = 15000;
static constexpr size_t HIST_CAP = 240;  // 60 min @ 15s

struct HistSample {
  uint32_t up;
  float c;
};

OneWire oneWire(PIN_ONEWIRE);
DallasTemperature sensors(&oneWire);
// VCOMH0 = max contrast control range on SH1106 (NONAME often barely dims)
U8G2_SH1106_128X64_VCOMH0_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE, PIN_SCL, PIN_SDA);
WebServer server(80);

bool oledOk = false;
bool sensorOk = false;
uint8_t oledAddr = 0x3C;
float lastTempC = NAN;
uint32_t lastSampleMs = 0;
uint32_t lastHistMs = 0;
uint32_t tempRequestMs = 0;
bool tempPending = false;

// OLED: exactly 11 steps × ~10% (0%..100%), wrap
static const uint8_t OLED_LEVELS[] = {0, 25, 51, 76, 102, 128, 153, 179, 204, 230, 255};
static constexpr size_t OLED_LEVEL_N = sizeof(OLED_LEVELS) / sizeof(OLED_LEVELS[0]);
static_assert(OLED_LEVEL_N == 11, "brightness must be 11 steps");
static size_t oledLevelIdx = 0;  // start 0%
static uint8_t oledContrast = OLED_LEVELS[0];
static constexpr uint32_t SCROLL_EVERY_MS = 180;  // 3x slower again (~5.5 fps)
static constexpr int16_t BOUNCE_SPEED = 2;       // |dx|/|dy| pixels per frame
static constexpr uint32_t BLANK_EVERY_MS = 5UL * 60UL * 1000UL;
static constexpr uint32_t BLANK_MS = 1500;
static constexpr uint32_t INVERT_EVERY_MS = 7UL * 60UL * 1000UL;
static constexpr uint32_t INVERT_MS = 400;
static constexpr uint32_t BTN_DEBOUNCE_MS = 35;
static constexpr uint32_t BRIGHT_FLASH_MS = 800;  // show level % long enough to judge dim
struct BrightBtn {
  int pin;
  bool rawPressed;
  bool stablePressed;
  uint32_t changeMs;
};
static BrightBtn brightBtns[] = {
    {PIN_BRIGHT_PRIMARY, false, false, 0},  // GPIO27 first
    {PIN_BRIGHT_BOOT, false, false, 0},
};
static constexpr size_t BRIGHT_BTN_N = sizeof(brightBtns) / sizeof(brightBtns[0]);
static int16_t oledX = 8;
static int16_t oledY = 40;   // baseline Y
static int8_t oledDx = BOUNCE_SPEED;
static int8_t oledDy = BOUNCE_SPEED;
static uint32_t lastScrollMs = 0;
static uint32_t lastBlankMs = 0;
static uint32_t lastInvertMs = 0;
static bool oledBlanking = false;
static bool oledInverting = false;
static uint32_t oledFxUntilMs = 0;
static bool oledShowingLevel = false;
static uint32_t oledLevelUntilMs = 0;

HistSample histBuf[HIST_CAP];
size_t histCount = 0;  // filled count
size_t histStart = 0;  // ring start index

static const char INDEX_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="pl">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Termometr</title>
<style>
*{box-sizing:border-box}
html,body{margin:0;height:100%;background:#0a0a0a;color:#ddd;
font-family:system-ui,-apple-system,Segoe UI,sans-serif}
.wrap{min-height:100%;display:flex;flex-direction:column;padding:12px 12px 8px}
.chart-box{flex:1;min-height:240px;position:relative}
canvas{width:100%;height:100%;display:block;touch-action:none}
.hint{font-size:.75rem;opacity:.45;margin:6px 0 4px;text-align:center}
.temp{margin-top:auto;padding:8px 0 16px;text-align:center}
.temp .v{font-size:min(22vw,7rem);font-weight:700;line-height:1;letter-spacing:-.04em}
.temp .u{font-size:min(8vw,2.2rem);font-weight:600;margin-left:.15em}
</style>
</head>
<body>
<div class="wrap">
  <div class="chart-box"><canvas id="c"></canvas></div>
  <div class="hint">58–62 °C zielony · punkty = odczyty ESP · pion co 15 min od boot · 15 s</div>
  <div class="temp"><span class="v" id="v">--.-</span><span class="u">°C</span></div>
</div>
<script>
const KEY='termoHist_v3', MAX=480, BAND_LO=58, BAND_HI=62, MARK_MS=15*60*1000;
const $v=document.getElementById('v'), canvas=document.getElementById('c'), ctx=canvas.getContext('2d');

function loadLocal(){
  try{ const a=JSON.parse(localStorage.getItem(KEY)||'[]'); return Array.isArray(a)?a:[]; }
  catch(e){ return []; }
}
function saveLocal(a){
  try{ localStorage.setItem(KEY, JSON.stringify(a.slice(-MAX))); }
  catch(e){}
}
let hist=loadLocal();

function colorFor(t){
  if(t==null||isNaN(t)) return '#888';
  return (t>=BAND_LO&&t<=BAND_HI)?'#22c55e':'#ef4444';
}
function setTemp(t){
  if(t==null||isNaN(t)){$v.textContent='--.-';$v.style.color='#888';return}
  $v.textContent=Number(t).toFixed(1);
  $v.style.color=colorFor(t);
}
function mergeHist(serverPts){
  const map=new Map();
  for(const p of hist){
    if(p&&!isNaN(p.up)&&!isNaN(p.c)) map.set(p.up, {up:p.up,c:p.c});
  }
  for(const p of (serverPts||[])){
    if(p&&!isNaN(p.up)&&!isNaN(p.c)) map.set(p.up, {up:Number(p.up),c:Number(p.c)});
  }
  hist=[...map.values()].sort((a,b)=>a.up-b.up).slice(-MAX);
  saveLocal(hist);
}
function pushOne(t, up){
  if(t==null||isNaN(t)||up==null||isNaN(up)) return;
  up=Math.round(Number(up));
  t=Number(t);
  const last=hist[hist.length-1];
  if(last && Math.abs(last.up-up)<500){ last.c=t; last.up=up; }
  else hist.push({up:up,c:t});
  if(hist.length>MAX) hist=hist.slice(-MAX);
  saveLocal(hist);
}
function fmtUp(ms){
  const total=Math.max(0, Math.round(ms/60000));
  const h=Math.floor(total/60), m=total%60;
  if(h>0) return h+':'+String(m).padStart(2,'0');
  return m+'m';
}
function resize(){
  const r=canvas.parentElement.getBoundingClientRect();
  const dpr=window.devicePixelRatio||1;
  canvas.width=Math.max(1,Math.floor(r.width*dpr));
  canvas.height=Math.max(1,Math.floor(r.height*dpr));
  ctx.setTransform(dpr,0,0,dpr,0,0);
  draw();
}
function draw(){
  const W=canvas.clientWidth, H=canvas.clientHeight;
  ctx.clearRect(0,0,W,H);
  const pad={l:42,r:12,t:14,b:30};
  const plotW=W-pad.l-pad.r, plotH=H-pad.t-pad.b;
  ctx.fillStyle='#111';
  ctx.fillRect(pad.l,pad.t,plotW,plotH);

  const pts=hist.filter(p=>p&&!isNaN(p.c)&&!isNaN(p.up));
  const lastUp=pts.length?pts[pts.length-1].up:0;
  // X always from boot (0) to at least next 15-min boundary after last sample
  let uMin=0;
  let uMax=Math.max(MARK_MS, Math.ceil((lastUp+1)/MARK_MS)*MARK_MS);
  // if we somehow have older negative (shouldn't), clamp
  if(pts.length){
    uMax=Math.max(uMax, pts[pts.length-1].up + 1000);
  }
  const uspan=Math.max(1, uMax-uMin);
  const xOf=up=>pad.l+((up-uMin)/uspan)*plotW;

  let ymin=BAND_LO, ymax=BAND_HI;
  if(pts.length){
    ymin=Math.min(...pts.map(p=>p.c), BAND_LO);
    ymax=Math.max(...pts.map(p=>p.c), BAND_HI);
  }
  const yspan=Math.max(2, ymax-ymin);
  ymin-=yspan*0.1; ymax+=yspan*0.1;
  const yOf=c=>pad.t+plotH-((c-ymin)/(ymax-ymin))*plotH;

  // green band
  const yHi=yOf(BAND_HI), yLo=yOf(BAND_LO);
  ctx.fillStyle='rgba(34,197,94,0.14)';
  ctx.fillRect(pad.l, yHi, plotW, Math.max(1,yLo-yHi));

  // Y grid
  ctx.font='11px system-ui';
  for(let i=0;i<=4;i++){
    const c=ymin+(ymax-ymin)*(i/4);
    const y=yOf(c);
    ctx.strokeStyle='#1a1a1a';
    ctx.beginPath(); ctx.moveTo(pad.l,y); ctx.lineTo(pad.l+plotW,y); ctx.stroke();
    ctx.fillStyle='#888'; ctx.textAlign='right';
    ctx.fillText(c.toFixed(0), pad.l-6, y+3);
  }

  // Vertical 15-min cutoffs from boot: 0, 15, 30, ... always visible
  ctx.font='11px system-ui';
  for(let m=0; m<=uMax+1; m+=MARK_MS){
    const x=xOf(m);
    if(x<pad.l-1 || x>pad.l+plotW+1) continue;
    ctx.strokeStyle='rgba(250,250,250,0.55)';
    ctx.lineWidth=1.5;
    ctx.setLineDash([]);
    ctx.beginPath();
    ctx.moveTo(x, pad.t);
    ctx.lineTo(x, pad.t+plotH);
    ctx.stroke();
    // tick label under axis
    ctx.fillStyle='#e5e5e5';
    ctx.textAlign='center';
    ctx.fillText(fmtUp(m), x, H-8);
  }

  ctx.strokeStyle='#333'; ctx.lineWidth=1;
  ctx.strokeRect(pad.l,pad.t,plotW,plotH);

  if(!pts.length){
    ctx.fillStyle='#666'; ctx.font='14px system-ui'; ctx.textAlign='center';
    ctx.fillText('Brak danych — czekam…', W/2, H/2);
    return;
  }

  // line under points
  if(pts.length>=2){
    ctx.lineWidth=2; ctx.lineJoin='round'; ctx.lineCap='round';
    for(let i=1;i<pts.length;i++){
      const a=pts[i-1], b=pts[i];
      ctx.strokeStyle=colorFor(b.c);
      ctx.beginPath();
      ctx.moveTo(xOf(a.up), yOf(a.c));
      ctx.lineTo(xOf(b.up), yOf(b.c));
      ctx.stroke();
    }
  }

  // clear individual points
  for(let i=0;i<pts.length;i++){
    const p=pts[i];
    const x=xOf(p.up), y=yOf(p.c);
    const r=(i===pts.length-1)?6:4.5;
    ctx.beginPath();
    ctx.arc(x,y,r,0,Math.PI*2);
    ctx.fillStyle=colorFor(p.c);
    ctx.fill();
    ctx.lineWidth=2;
    ctx.strokeStyle='#fff';
    ctx.stroke();
  }
}

async function tick(){
  try{
    const r=await fetch('/api/t',{cache:'no-store'});
    const j=await r.json();
    if(j && Array.isArray(j.hist)) mergeHist(j.hist);
    const t=(j&&j.ok)?Number(j.c):NaN;
    const up=(j&&j.up!=null)?Number(j.up):NaN;
    setTemp(t);
    pushOne(t, up);
    draw();
  }catch(e){
    if(hist.length) setTemp(hist[hist.length-1].c);
    draw();
  }
}
window.addEventListener('resize', resize);
resize();
if(hist.length) setTemp(hist[hist.length-1].c);
tick();
setInterval(tick, 15000);
</script>
</body>
</html>

)HTML";

static void ledsOff() {
  pinMode(PIN_LED_DEVKIT, OUTPUT);
  digitalWrite(PIN_LED_DEVKIT, LOW);
  pinMode(PIN_LED_HUZZAH, OUTPUT);
  digitalWrite(PIN_LED_HUZZAH, HIGH);
#ifdef LED_BUILTIN
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
#endif
}

static bool i2cAck(uint8_t a) {
  Wire.beginTransmission(a);
  return Wire.endTransmission() == 0;
}

static void histPush(uint32_t up, float c) {
  if (isnan(c)) {
    return;
  }
  if (histCount > 0) {
    const size_t lastIdx = (histStart + histCount - 1) % HIST_CAP;
    // replace if same 15s bucket (~)
    if (histBuf[lastIdx].up + 2000UL >= up) {
      histBuf[lastIdx].up = up;
      histBuf[lastIdx].c = c;
      return;
    }
  }
  if (histCount < HIST_CAP) {
    const size_t idx = (histStart + histCount) % HIST_CAP;
    histBuf[idx] = {up, c};
    histCount++;
  } else {
    histBuf[histStart] = {up, c};
    histStart = (histStart + 1) % HIST_CAP;
  }
}

static void oledSh1106CmdArg(uint8_t cmd, uint8_t arg) {
  // Raw I2C co=0 (command stream): cmd then arg — same as Adafruit ssd1306_command×2
  Wire.beginTransmission(oledAddr);
  Wire.write((uint8_t)0x00);
  Wire.write(cmd);
  Wire.write(arg);
  Wire.endTransmission();
}

static void oledApplyContrast() {
  if (!oledOk || oledAddr == 0) {
    return;
  }
  // Map level → precharge / VCOM so cheap SH1106 panels actually look different.
  // pct 0..100 from current index.
  const unsigned pct = (unsigned)oledLevelIdx * 10u;
  // Pre-charge 0xD9: lower phases = dimmer. Keep both nibbles in useful range.
  const uint8_t phase1 = (uint8_t)(1 + (pct * 14) / 100);   // 1..15
  const uint8_t phase2 = (uint8_t)(1 + (pct * 14) / 100);   // 1..15
  const uint8_t precharge = (uint8_t)((phase2 << 4) | phase1);
  // VCOMH 0xDB: 0x00 maximizes contrast range (VCOMH0); rise slightly at top end
  const uint8_t vcom = (pct >= 90) ? 0x40 : 0x00;

  // 1) U8g2 path (SendCmd+SendArg)
  u8g2.setContrast(oledContrast);
  // 2) Explicit SH1106 registers (cmd+arg, NOT cmd+cmd — previous bug)
  u8g2.sendF("ca", 0x081, oledContrast);
  u8g2.sendF("ca", 0x0d9, precharge);
  u8g2.sendF("ca", 0x0db, vcom);
  // 3) Charge pump stay on (external/internal modules)
  u8g2.sendF("ca", 0x08d, 0x014);
  u8g2.sendF("c", 0x0af);  // display ON
  // 4) Raw Wire belt-and-suspenders (Adafruit-style)
  oledSh1106CmdArg(0x81, oledContrast);
  oledSh1106CmdArg(0xd9, precharge);
  oledSh1106CmdArg(0xdb, vcom);
}

static void oledApplyContrastLogged() {
  oledApplyContrast();
  const unsigned pct = (unsigned)oledLevelIdx * 10u;
  const uint8_t phase = (uint8_t)(1 + (pct * 14) / 100);
  const uint8_t precharge = (uint8_t)((phase << 4) | phase);
  const uint8_t vcom = (pct >= 90) ? 0x40 : 0x00;
  Serial.printf("OLED dim contrast=%u pre=0x%02X vcom=0x%02X pct=%u%%\n",
                (unsigned)oledContrast, (unsigned)precharge, (unsigned)vcom, pct);
}

static void drawTemp(float tC);  // fwd
static void drawBrightnessFlash();  // fwd
static void oledPickRandomVelocity();  // fwd

static unsigned oledLevelPercent() {
  // 11 steps × 10%: idx 0→0% … idx 10→100%
  return (unsigned)oledLevelIdx * 10u;
}

static void oledCycleBrightness(int fromPin) {
  oledLevelIdx = (oledLevelIdx + 1) % OLED_LEVEL_N;
  oledContrast = OLED_LEVELS[oledLevelIdx];

  // Cancel blank so the % flash is visible
  oledBlanking = false;
  oledShowingLevel = true;
  oledLevelUntilMs = millis() + BRIGHT_FLASH_MS;
  drawBrightnessFlash();  // sends pixels then applies contrast
  oledApplyContrastLogged();

  if (fromPin < 0) {
    Serial.printf("BTN serial brightness %u/%u contrast=%u pct=%u%%\n",
                  (unsigned)(oledLevelIdx + 1), (unsigned)OLED_LEVEL_N,
                  (unsigned)oledContrast, oledLevelPercent());
  } else {
    Serial.printf("BTN GPIO%d brightness %u/%u contrast=%u pct=%u%%\n",
                  fromPin, (unsigned)(oledLevelIdx + 1), (unsigned)OLED_LEVEL_N,
                  (unsigned)oledContrast, oledLevelPercent());
  }
}

static void pollBrightButtons(uint32_t now) {
  for (size_t i = 0; i < BRIGHT_BTN_N; i++) {
    BrightBtn &b = brightBtns[i];
    const bool pressed = digitalRead(b.pin) == LOW;  // active-low to GND
    if (pressed != b.rawPressed) {
      b.rawPressed = pressed;
      b.changeMs = now;
      Serial.printf("BTN raw GPIO%d %s\n", b.pin, pressed ? "LOW" : "HIGH");
    }
    if ((uint32_t)(now - b.changeMs) < BTN_DEBOUNCE_MS) {
      continue;
    }
    if (pressed == b.stablePressed) {
      continue;
    }
    b.stablePressed = pressed;
    if (pressed) {
      oledCycleBrightness(b.pin);
    } else {
      Serial.printf("BTN release GPIO%d\n", b.pin);
    }
  }
}

static void pollSerialBright(uint32_t now) {
  (void)now;
  while (Serial.available() > 0) {
    const int ch = Serial.read();
    if (ch == 'b' || ch == 'B') {
      oledCycleBrightness(-1);  // prove path without BOOT/RTS
    }
  }
}

static int oledMeasureBlockW(const char *line) {
  u8g2.setFont(u8g2_font_logisoso32_tn);
  const int tw = u8g2.getStrWidth(line);
  u8g2.setFont(u8g2_font_10x20_tf);
  const int cw = u8g2.getStrWidth("C");
  return tw + 4 + cw;
}

// Full wipe every frame — kills SH1106 left-gutter ghosts / leftover sprites
static void oledClearFrame() {
  u8g2.clearBuffer();
  u8g2.setDrawColor(0);
  u8g2.drawBox(0, 0, 128, 64);
  u8g2.setDrawColor(1);
  u8g2.setClipWindow(0, 0, 128, 64);
}

static void oledFormatTemp(char *line, size_t n, float tC) {
  if (isnan(tC)) {
    // no dots/colon (avoid "--.-" looking like :: on the left)
    snprintf(line, n, "----");
  } else {
    snprintf(line, n, "%.1f", tC);
  }
  // belt: strip any ':' (time-style) if it ever appears
  for (char *p = line; *p; ++p) {
    if (*p == ':') {
      *p = ' ';
    }
  }
}

static void drawBrightnessFlash() {
  if (!oledOk) {
    return;
  }
  // Full-width bar + big % so panel brightness is obvious (not just text)
  const unsigned pct = oledLevelPercent();
  char line[12];
  snprintf(line, sizeof(line), "%u%%", pct);
  oledClearFrame();
  u8g2.setDrawColor(1);
  const int barW = (int)((128u * pct) / 100u);
  if (barW > 0) {
    u8g2.drawBox(0, 0, barW, 14);
  }
  // At mid/high levels fill a big block — contrast shows on solid pixels
  if (pct >= 30) {
    u8g2.drawBox(8, 18, 112, 28);
    u8g2.setDrawColor(0);
  }
  u8g2.setFont(u8g2_font_logisoso32_tf);
  const int tw = u8g2.getStrWidth(line);
  u8g2.drawStr((128 - tw) / 2, 44, line);
  u8g2.setDrawColor(1);
  u8g2.setFont(u8g2_font_6x12_tf);
  char sub[28];
  snprintf(sub, sizeof(sub), "c=%u step %u/11", (unsigned)oledContrast,
           (unsigned)(oledLevelIdx + 1));
  const int sw = u8g2.getStrWidth(sub);
  u8g2.drawStr((128 - sw) / 2, 62, sub);
  // black out SH1106 unused left columns so no ghost dots
  u8g2.setDrawColor(0);
  u8g2.drawBox(0, 0, 2, 64);
  u8g2.sendBuffer();
  oledApplyContrast();  // re-apply after pixels (some panels need this)
}

static void drawTemp(float tC) {
  if (!oledOk) {
    return;
  }
  if (oledShowingLevel) {
    drawBrightnessFlash();
    return;
  }
  if (oledBlanking) {
    oledClearFrame();
    u8g2.sendBuffer();
    return;
  }
  char line[16];
  oledFormatTemp(line, sizeof(line), tC);

  u8g2.setFont(u8g2_font_logisoso32_tn);
  const int tw = u8g2.getStrWidth(line);
  const int gap = 4;

  oledClearFrame();
  u8g2.setDrawColor(1);
  u8g2.setFont(u8g2_font_logisoso32_tn);
  u8g2.drawStr(oledX, oledY, line);
  u8g2.setFont(u8g2_font_10x20_tf);
  u8g2.drawStr(oledX + tw + gap, oledY - 4, "C");
  // SH1106: force-clear 2px left gutter (common ghost/colon artifact)
  u8g2.setDrawColor(0);
  u8g2.drawBox(0, 0, 2, 64);
  u8g2.sendBuffer();
}

static void drawApInfo() {
  if (!oledOk) {
    return;
  }
  oledClearFrame();
  u8g2.setDrawColor(1);
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(2, 12, "WiFi AP");
  u8g2.drawStr(2, 28, AP_SSID);
  u8g2.drawStr(2, 44, AP_IP_STR);
  u8g2.drawStr(2, 60, "open / chart");
  u8g2.setDrawColor(0);
  u8g2.drawBox(0, 0, 2, 64);
  u8g2.sendBuffer();
}

static void handleRoot() {
  server.send_P(200, "text/html; charset=utf-8", INDEX_HTML);
}

static void handleApiT() {
  // Build JSON with current + hist array (ESP is source of truth)
  String out;
  out.reserve(64 + histCount * 28);
  const uint32_t up = millis();
  if (isnan(lastTempC)) {
    out += "{\"ok\":false,\"c\":null,\"up\":";
  } else {
    out += "{\"ok\":true,\"c\":";
    out += String(lastTempC, 2);
    out += ",\"up\":";
  }
  out += String(up);
  out += ",\"hist\":[";
  for (size_t i = 0; i < histCount; i++) {
    const HistSample &s = histBuf[(histStart + i) % HIST_CAP];
    if (i) {
      out += ',';
    }
    out += "{\"up\":";
    out += String(s.up);
    out += ",\"c\":";
    out += String(s.c, 2);
    out += '}';
  }
  out += "]}";
  server.send(200, "application/json", out);
}

static void startAp() {
  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1),
                    IPAddress(255, 255, 255, 0));
  const bool ok = WiFi.softAP(AP_SSID);
  Serial.printf("SoftAP %s SSID=\"%s\" (open)\n", ok ? "OK" : "FAIL", AP_SSID);
  Serial.printf("AP IP: %s\n", WiFi.softAPIP().toString().c_str());
  Serial.println(F("http://192.168.4.1/  /api/t (+hist, 15min marks)"));

  server.on("/", handleRoot);
  server.on("/api/t", handleApiT);
  server.onNotFound([]() { server.send(404, "text/plain", "Not found"); });
  server.begin();
}

static void sampleTempStart() {
  if (!sensorOk || tempPending) {
    return;
  }
  sensors.setWaitForConversion(false);
  sensors.requestTemperatures();
  tempPending = true;
  tempRequestMs = millis();
}

static void sampleTempPoll(uint32_t now) {
  if (!tempPending) {
    return;
  }
  // 12-bit conversion ~750ms; don't block the bounce loop
  if ((int32_t)(now - tempRequestMs) < 750) {
    return;
  }
  tempPending = false;
  float tC = sensors.getTempCByIndex(0);
  if (tC <= DEVICE_DISCONNECTED_C) {
    lastTempC = NAN;
    Serial.println(F("DS18B20 FAIL"));
  } else {
    lastTempC = tC;
    Serial.printf("T=%.2f C hist=%u\n", tC, (unsigned)histCount);
  }
}

void setup() {
  ledsOff();
  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.println(F("=== DS18B20 + SH1106 + softAP chart v5 (dim+btn+shift) ==="));

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);
  delay(30);

  if (i2cAck(0x3C)) {
    oledAddr = 0x3C;
  } else if (i2cAck(0x3D)) {
    oledAddr = 0x3D;
  } else {
    oledAddr = 0;
  }

  if (oledAddr) {
    u8g2.setI2CAddress(oledAddr << 1);
    if (u8g2.begin()) {
      u8g2.setContrast(oledContrast);
      u8g2.setPowerSave(0);
      oledOk = true;
      Serial.printf("OLED SH1106 OK @ 0x%02X\n", oledAddr);
    } else {
      Serial.println(F("OLED begin FAIL"));
    }
  } else {
    Serial.println(F("OLED no ACK"));
  }

  sensors.begin();
  sensorOk = sensors.getDeviceCount() > 0;
  Serial.printf("DS18B20: %d\n", sensors.getDeviceCount());
  if (sensorOk) {
    sensors.setResolution(12);
  }

  startAp();
  drawApInfo();
  delay(2500);

  sensors.setWaitForConversion(true);
  sensors.requestTemperatures();
  lastTempC = sensors.getTempCByIndex(0);
  if (lastTempC <= DEVICE_DISCONNECTED_C) {
    lastTempC = NAN;
  }
  sensors.setWaitForConversion(false);
  histPush(millis(), lastTempC);
  lastHistMs = millis();
  const uint32_t btnNow = millis();
  for (size_t i = 0; i < BRIGHT_BTN_N; i++) {
    pinMode(brightBtns[i].pin, INPUT_PULLUP);
    delay(1);
    const bool pressed = digitalRead(brightBtns[i].pin) == LOW;
    brightBtns[i].rawPressed = pressed;
    brightBtns[i].stablePressed = pressed;
    brightBtns[i].changeMs = btnNow;
    Serial.printf("BTN init GPIO%d level=%s\n", brightBtns[i].pin,
                  pressed ? "LOW(pressed?)" : "HIGH(idle)");
  }

  oledPickRandomVelocity();
  oledX = 16;
  oledY = 40;
  drawTemp(lastTempC);
  lastSampleMs = millis();
  lastScrollMs = millis();
  lastBlankMs = millis();
  lastInvertMs = millis();
  ledsOff();
  oledApplyContrast();
  Serial.printf("OLED contrast=%u pct=%u%% (11x10%%), BOUNCE dx=%d dy=%d every %lums\n",
                (unsigned)oledContrast, oledLevelPercent(), (int)oledDx, (int)oledDy,
                (unsigned long)SCROLL_EVERY_MS);
  Serial.printf("Brightness PRIMARY=GPIO%d->GND, also BOOT=GPIO%d (debounce %lums)\n",
                PIN_BRIGHT_PRIMARY, PIN_BRIGHT_BOOT, (unsigned long)BTN_DEBOUNCE_MS);
  Serial.println(F("Serial: send 'b' to cycle brightness (proof without BOOT/RTS)"));
  Serial.print(F("OLED levels:"));
  for (size_t i = 0; i < OLED_LEVEL_N; i++) {
    Serial.printf(" %u", (unsigned)OLED_LEVELS[i]);
  }
  Serial.println();
}

static void oledPickRandomVelocity() {
  // Non-zero dx/dy with independent signs — billiard-style bounce
  static const int8_t choices[] = {-BOUNCE_SPEED, BOUNCE_SPEED};
  oledDx = choices[esp_random() & 1];
  oledDy = choices[esp_random() & 1];
}

static void oledAdvanceScrollPos() {
  char line[16];
  oledFormatTemp(line, sizeof(line), lastTempC);
  const int blockW = oledMeasureBlockW(line);
  u8g2.setFont(u8g2_font_logisoso32_tn);
  const int ascent = u8g2.getAscent();          // typically ~32
  const int descent = -u8g2.getDescent();       // pixels below baseline
  // Keep out of SH1106 2px left gutter (avoids ghost dots/colon)
  const int minX = 2;
  const int maxX = 128 - blockW;
  const int minY = ascent;                      // top of glyphs at y=0
  const int maxY = 64 - descent;                // bottom of glyphs at y=64

  if (oledDx == 0) {
    oledDx = BOUNCE_SPEED;
  }
  if (oledDy == 0) {
    oledDy = BOUNCE_SPEED;
  }

  oledX += oledDx;
  oledY += oledDy;

  if (oledX <= minX) {
    oledX = minX;
    oledDx = (int8_t)abs((int)oledDx);
  } else if (oledX >= maxX) {
    oledX = maxX;
    oledDx = (int8_t)-abs((int)oledDx);
  }

  if (oledY <= minY) {
    oledY = minY;
    oledDy = (int8_t)abs((int)oledDy);
  } else if (oledY >= maxY) {
    oledY = maxY;
    oledDy = (int8_t)-abs((int)oledDy);
  }

  // Clamp if text width grew (e.g. 9.9 -> 10.0) so we stay on-screen
  if (oledX > maxX) {
    oledX = maxX;
  }
  if (oledX < minX) {
    oledX = minX;
  }
  if (oledY > maxY) {
    oledY = maxY;
  }
  if (oledY < minY) {
    oledY = minY;
  }
}

static void oledSmoothScroll(uint32_t now) {
  if (!oledOk) {
    return;
  }
  // Catch up any missed frames (e.g. after WiFi/sensor work) so bounce never stalls
  if (lastScrollMs == 0) {
    lastScrollMs = now;
  }
  bool moved = false;
  while ((int32_t)(now - lastScrollMs) >= (int32_t)SCROLL_EVERY_MS) {
    lastScrollMs += SCROLL_EVERY_MS;
    oledAdvanceScrollPos();
    moved = true;
    // safety: don't spin forever if clock jumped
    if ((int32_t)(now - lastScrollMs) > (int32_t)(SCROLL_EVERY_MS * 50)) {
      lastScrollMs = now;
      break;
    }
  }
  // Always redraw when we moved, including during invert; skip blank / % flash
  if (moved && !oledBlanking && !oledShowingLevel) {
    drawTemp(lastTempC);
  }
}

static void oledAntiBurnIn(uint32_t now) {
  if (!oledOk) {
    return;
  }

  // Bounce ALWAYS advances first (even during blank/invert)
  oledSmoothScroll(now);

  // End brightness % flash (0.5s)
  if (oledShowingLevel && (int32_t)(now - oledLevelUntilMs) >= 0) {
    oledShowingLevel = false;
    oledApplyContrast();
    drawTemp(lastTempC);
  }

  // End timed effects
  if ((oledBlanking || oledInverting) && (int32_t)(now - oledFxUntilMs) >= 0) {
    if (oledInverting) {
      u8g2.sendF("c", 0x0a6);  // normal display
      oledInverting = false;
    }
    oledBlanking = false;
    oledApplyContrast();
    if (!oledShowingLevel) {
      drawTemp(lastTempC);
    }
  }

  // Brief full blank every 5 min (scroll keeps moving in background)
  if (!oledBlanking && !oledInverting && !oledShowingLevel &&
      now - lastBlankMs >= BLANK_EVERY_MS) {
    lastBlankMs = now;
    oledBlanking = true;
    oledFxUntilMs = now + BLANK_MS;
    u8g2.clearBuffer();
    u8g2.sendBuffer();
  }

  // Short invert pulse every 7 min — keep scrolling under invert
  if (!oledBlanking && !oledInverting && !oledShowingLevel &&
      now - lastInvertMs >= INVERT_EVERY_MS) {
    lastInvertMs = now;
    oledInverting = true;
    oledFxUntilMs = now + INVERT_MS;
    u8g2.sendF("c", 0x0a7);  // invert on
  }
}

void loop() {
  const uint32_t now = millis();
  // OLED bounce first — never wait on sensor/WiFi before moving
  pollBrightButtons(now);
  pollSerialBright(now);
  oledAntiBurnIn(now);

  sampleTempPoll(now);
  if (!tempPending && now - lastSampleMs >= 1000) {
    lastSampleMs = now;
    sampleTempStart();
  }

  server.handleClient();
  ledsOff();

  if (now - lastHistMs >= HIST_INTERVAL_MS) {
    lastHistMs = now;
    histPush(now, lastTempC);
  }
}
