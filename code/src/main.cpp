// ============================================================
//  main.cpp — BasketBot Ana Giriş
//  Core 0: WiFi + WebSocket
//  Core 1: Motor + Sensör + State Machine
// ============================================================

#include <Arduino.h>
#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include "config.h"
#include "motor.h"
#include "catapult.h"
#include "state_machine.h"
#include "sensors/hcsr04.h"
#include "sensors/tcs3200.h"
#include "sensors/tcrt5000.h"
#include "gyro.h"

// ── Mod ──────────────────────────────────────────────────────
enum Mode { MANUAL, AUTO };
volatile Mode mode = MANUAL;

// ── Nesneler ─────────────────────────────────────────────────
MotorController motors;
Catapult        catapult;
USSensors       us;
TCS3200         colorSensor;
TCS3200         frontSensor;
TCRT5000        lineSensor;
StateMachine    sm;
Gyro            gyro;

AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

// ── Global değişkenler ────────────────────────────────────────
volatile uint8_t manualSpeed = MOTOR_SPEED_NORMAL;
int   score   = 0;
int   g_zone  = 0;
int   g_rgb_r = 0, g_rgb_g = 0, g_rgb_b = 0;
int   g_frgb_r = 0, g_frgb_g = 0, g_frgb_b = 0;
float g_gyro_angle = 0;
float g_target_angle = -20.0f; // Otonom yönelme hedef açısı (varsayılan sağa 20 derece, sola ise +20 derece)

int g_servo1_angle = 0;   // Servo 1 hazırlık açısı
int g_servo2_angle = 90;  // Servo 2 hazırlık açısı

String g_calib_status = "";

// ── Zone ismi yardımcısı ──────────────────────────────────────
const char* zoneKey(int z) {
    switch(z) {
        case 1: return "mukavva-baslangic";
        case 2: return "yesil-5puan";
        case 3: return "mavi-3puan";
        case 4: return "kirmizi-2puan";
        default: return "bilinmiyor";
    }
}

// ── Web arayüzü ───────────────────────────────────────────────
const char HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html lang="tr">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>BasketBot</title>
<style>
*{box-sizing:border-box;margin:0;padding:0}
body{font-family:-apple-system,sans-serif;background:#1a1a18;color:#e8e6df;display:flex;flex-direction:column;align-items:center;padding:20px;min-height:100vh}
h1{font-size:20px;font-weight:600;margin-bottom:2px}
.sub{font-size:11px;color:#73726c;margin-bottom:16px}
.cards{display:flex;gap:8px;width:100%;max-width:400px;margin-bottom:14px}
.card{flex:1;background:#2a2a28;border-radius:10px;padding:10px;text-align:center;border:.5px solid #3a3a38}
.cv{font-size:18px;font-weight:600}.cl{font-size:11px;color:#73726c;margin-top:2px}
#sv{color:#1d9e75}#scv{color:#378add}
.sbtns{display:flex;gap:4px;justify-content:center;margin-top:5px}
.sbtn{padding:2px 9px;border-radius:5px;font-size:11px;border:.5px solid #378add;background:#1a2a3a;color:#378add;cursor:pointer}
.sbtn.r{border-color:#73726c;background:transparent;color:#73726c}
.modes{display:flex;gap:8px;width:100%;max-width:400px;margin-bottom:14px}
.mbtn{flex:1;height:38px;border-radius:9px;font-size:12px;font-weight:500;cursor:pointer;border:.5px solid #3a3a38;background:#2a2a28;color:#73726c}
.mbtn.on{background:#1a3028;border-color:#1d9e75;color:#1d9e75}
.spd{width:100%;max-width:400px;margin-bottom:14px}
.spd label{font-size:11px;color:#73726c;display:block;margin-bottom:5px}
input[type=range]{width:100%;accent-color:#1d9e75}
.spdv{font-size:12px;text-align:right;margin-top:3px;color:#e8e6df}
.ctrl{display:grid;grid-template-columns:repeat(3,72px);gap:8px;margin-bottom:14px}
.btn{width:72px;height:72px;border-radius:10px;border:.5px solid #3a3a38;background:#2a2a28;color:#e8e6df;font-size:22px;cursor:pointer;display:flex;align-items:center;justify-content:center;user-select:none}
.btn:active{background:#1d9e75}.btn.d:active{background:#a32d2d}.empty{visibility:hidden}
.fire{width:100%;max-width:400px;margin-bottom:14px}
.fbtn{width:100%;height:48px;border-radius:9px;border:.5px solid #a32d2d;background:#2a2a28;color:#e8e6df;font-size:14px;font-weight:500;cursor:pointer}
.fbtn:active{background:#a32d2d}.fbtn:disabled{opacity:.4;pointer-events:none}
.auto{width:100%;max-width:400px;margin-bottom:14px;display:flex;gap:8px}
.abtn{flex:1;height:48px;border-radius:9px;font-size:13px;font-weight:500;cursor:pointer;border:.5px solid #1d9e75;background:#1a2a28;color:#1d9e75}
.abtn:active{background:#1d9e75;color:#fff}
.stpbtn{flex:1;height:48px;border-radius:9px;font-size:13px;font-weight:500;cursor:pointer;border:.5px solid #a32d2d;background:#2a1a1a;color:#a32d2d}
.stpbtn:active{background:#a32d2d;color:#fff}
.sens-wrap{width:100%;max-width:400px;margin-bottom:14px}
.sens-title{font-size:11px;color:#73726c;margin-bottom:6px}
.sens-card{background:#2a2a28;border-radius:8px;padding:8px;text-align:center;border:.5px solid #3a3a38}
.sens-val{font-size:16px;font-weight:500;color:#378add}
.sens-lbl{font-size:10px;color:#73726c;margin-top:2px}
.zone-card{background:#2a2a28;border-radius:8px;padding:8px;display:flex;align-items:center;justify-content:space-between;border:.5px solid #3a3a38}
.zone-ind{width:20px;height:20px;border-radius:50%;background:#3a3a38;flex-shrink:0}
.zone-val{font-size:13px;font-weight:500}
.zone-lbl{font-size:10px;color:#73726c}
.log-t{font-size:11px;color:#73726c;margin-bottom:5px;width:100%;max-width:400px}
#log{width:100%;max-width:400px;background:#2a2a28;border:.5px solid #3a3a38;border-radius:9px;padding:9px;height:100px;overflow-y:auto;font-size:11px;font-family:monospace;color:#73726c}
#log p{margin-bottom:1px}#log p:last-child{color:#e8e6df}
.conn{font-size:11px;color:#73726c;margin-top:10px;display:flex;align-items:center;gap:5px}
.dot{width:7px;height:7px;border-radius:50%;background:#a32d2d}.dot.on{background:#1d9e75}
.hidden{display:none}
</style>
</head>
<body>
<h1>🏀 BasketBot</h1>
<p class="sub">ELE 495 — RC + Otonom</p>

<div class="cards">
  <div class="card"><div class="cv" id="sv">Bekliyor</div><div class="cl">Durum</div></div>
  <div class="card">
    <div class="cv" id="scv">0</div><div class="cl">Skor</div>
    <div class="sbtns">
      <button class="sbtn" onclick="s('SCORE_ADD')">+1</button>
      <button class="sbtn r" onclick="if(confirm('Sifirla?'))s('SCORE_RESET')">Sıfırla</button>
    </div>
  </div>
</div>

<div class="modes">
  <button class="mbtn on" id="bm" onclick="setMode('MANUAL')">Manuel RC</button>
  <button class="mbtn"    id="ba" onclick="setMode('AUTO')">Otonom</button>
</div>

<div id="mpanel">
  <div class="spd">
    <label>Hız</label>
    <input type="range" min="60" max="255" value="160"
      oninput="document.getElementById('spv').textContent=this.value+'/255';s('V'+this.value)">
    <div class="spdv" id="spv">160/255</div>
  </div>
  <div class="ctrl">
    <div class="empty"></div>
    <button class="btn" ontouchstart="s('F')" ontouchend="s('S')" onmousedown="s('F')" onmouseup="s('S')">▲</button>
    <div class="empty"></div>
    <button class="btn" ontouchstart="s('L')" ontouchend="s('S')" onmousedown="s('L')" onmouseup="s('S')">◀</button>
    <button class="btn d" onclick="s('S')">⏹</button>
    <button class="btn" ontouchstart="s('R')" ontouchend="s('S')" onmousedown="s('R')" onmouseup="s('S')">▶</button>
    <div class="empty"></div>
    <button class="btn" ontouchstart="s('B')" ontouchend="s('S')" onmousedown="s('B')" onmouseup="s('S')">▼</button>
    <div class="empty"></div>
  </div>
  <div class="fire">
    <button class="fbtn" id="fb" onclick="fire()">🏀 ATEŞ ET</button>
  </div>
  <div style="width:100%;max-width:400px;margin-bottom:14px;background:#2a2a28;border-radius:10px;padding:12px;border:.5px solid #3a3a38">
    <div style="font-size:11px;color:#73726c;margin-bottom:10px">Servo Kalibrasyonu</div>
    <div style="margin-bottom:10px">
      <div style="display:flex;justify-content:space-between;font-size:11px;color:#73726c;margin-bottom:4px">
        <span>Hazirlik Acisi</span><span id="s1v">0&#176;</span>
      </div>
      <input type="range" min="0" max="180" value="0" oninput="document.getElementById('s1v').textContent=this.value+'&#176;';s('SR'+this.value)">
    </div>
    <div style="display:flex;gap:6px">
      <button onclick="s('SERVO_TEST')" style="flex:1;height:36px;border-radius:8px;border:.5px solid #1d9e75;background:#1a3028;color:#1d9e75;font-size:12px;cursor:pointer">Test Et</button>
      <button onclick="s('SERVO_READY')" style="flex:1;height:36px;border-radius:8px;border:.5px solid #3a3a38;background:#2a2a28;color:#73726c;font-size:12px;cursor:pointer">Hazirlik</button>
    </div>
  </div>
</div>
<div style="width:100%;max-width:400px;margin-bottom:14px">
  <button onclick="if(confirm('ESP32 resetlensin mi?'))s('RESET')" 
    style="width:100%;height:36px;border-radius:8px;border:.5px solid #73726c;background:#2a2a28;color:#73726c;font-size:12px;cursor:pointer">
    🔄 Reset
  </button>
</div>
<div id="apanel" class="hidden auto">
  <button class="abtn"   onclick="s('AUTO_START')">▶ Görevi Başlat</button>
  <button class="stpbtn" onclick="s('AUTO_STOP')">⏹ Durdur</button>
</div>

<div class="sens-wrap">
  <div class="sens-title">Sensörler</div>

  <div class="zone-card">
    <div>
      <div class="zone-val" id="zone-name">Bilinmiyor</div>
      <div class="zone-lbl">Renk sensörü</div>
    </div>
    <div style="display:flex;align-items:center;gap:8px">
      <div class="zone-ind" id="zone-swatch" style="width:32px;height:32px;border-radius:6px;background:#3a3a38;border:.5px solid #555"></div>
      <div class="zone-ind" id="zone-ind"></div>
    </div>
  </div>

  <div style="display:grid;grid-template-columns:1fr 1fr;gap:6px;margin-top:6px">
    <div class="sens-card">
      <div style="font-size:10px;color:#73726c;margin-bottom:4px">Yan Sensör</div>
      <div id="side-swatch" style="width:32px;height:32px;border-radius:6px;background:#3a3a38;border:.5px solid #555;margin:0 auto 4px"></div>
      <div style="font-size:10px;color:#73726c" id="side-rgb">--</div>
    </div>
    <div class="sens-card">
      <div style="font-size:10px;color:#73726c;margin-bottom:4px">Ön Sensör</div>
      <div id="front-swatch" style="width:32px;height:32px;border-radius:6px;background:#3a3a38;border:.5px solid #555;margin:0 auto 4px"></div>
      <div style="font-size:10px;color:#73726c" id="front-rgb">--</div>
    </div>
  </div>
</div>

<div style="width:100%;max-width:400px;margin-bottom:14px;background:#2a2a28;border-radius:10px;padding:10px;border:.5px solid #3a3a38;display:flex;align-items:center;justify-content:space-between">
  <div>
    <div style="font-size:13px;font-weight:500">Jiroskop</div>
    <div style="font-size:11px;color:#73726c;margin-top:2px">Aci: <span id="gyro-angle">--</span></div>
  </div>
  <button onclick="s('GYRO_RESET')" style="padding:8px 16px;border-radius:8px;border:.5px solid #1d9e75;background:#1a3028;color:#1d9e75;font-size:12px;cursor:pointer">Sıfırla</button>
</div>

<div style="width:100%;max-width:400px;margin-bottom:14px;background:#2a2a28;border-radius:10px;padding:12px;border:.5px solid #3a3a38">
  <div style="font-size:11px;font-weight:500;color:#a0a09a;margin-bottom:6px">Otonom Dönüş Açısı Ayarı</div>
  <div style="font-size:10px;color:#73726c;margin-bottom:8px">Robotun başlangıç noktasından potaya döneceği açıyı ayarlayın</div>
  <div style="display:flex;justify-content:space-between;font-size:11px;color:#73726c;margin-bottom:4px">
    <span>Açı Değeri (Derece)</span><span id="ang_val">-20&#176;</span>
  </div>
  <input type="range" min="-90" max="90" value="-20" id="ang_slider" style="width:100%;accent-color:#1d9e75"
    oninput="document.getElementById('ang_val').textContent=this.value+'&#176;';s('SET_ANGLE_'+this.value)">
</div>

<div style="width:100%;max-width:400px;margin-bottom:14px;background:#2a2a28;border-radius:10px;padding:12px;border:.5px solid #3a3a38">
  <div style="font-size:11px;font-weight:500;color:#a0a09a;margin-bottom:6px">Yan Sensör Kalibrasyonu</div>
  <div style="font-size:10px;color:#73726c;margin-bottom:8px">Yan sensörü zemine tut, kaydet</div>
  <div style="display:grid;grid-template-columns:1fr 1fr;gap:6px;margin-bottom:8px">
    <button onclick="s('CALIB_0')" style="padding:8px 0;border-radius:7px;font-size:11px;border:.5px solid #c8a87a;background:#2a2018;color:#c8a87a;cursor:pointer">Mukavva</button>
    <button onclick="s('CALIB_1')" style="padding:8px 0;border-radius:7px;font-size:11px;border:.5px solid #2ecc40;background:#102010;color:#2ecc40;cursor:pointer">Yesil (5p)</button>
    <button onclick="s('CALIB_2')" style="padding:8px 0;border-radius:7px;font-size:11px;border:.5px solid #378add;background:#101a2a;color:#378add;cursor:pointer">Mavi (3p)</button>
    <button onclick="s('CALIB_3')" style="padding:8px 0;border-radius:7px;font-size:11px;border:.5px solid #e04040;background:#2a1010;color:#e04040;cursor:pointer">Kirmizi (2p)</button>
  </div>
  <button onclick="if(confirm('Yan kalibrasyon silinsin mi?'))s('CALIB_CLR')" style="width:100%;padding:6px 0;border-radius:7px;font-size:11px;border:.5px solid #73726c;background:#2a2a28;color:#73726c;cursor:pointer">Yan Sifirla</button>
  <div id="calib-msg" style="font-size:11px;color:#1d9e75;margin-top:8px;text-align:center;min-height:14px"></div>
</div>

<div style="width:100%;max-width:400px;margin-bottom:14px;background:#2a2a28;border-radius:10px;padding:12px;border:.5px solid #3a3a38">
  <div style="font-size:11px;font-weight:500;color:#a0a09a;margin-bottom:6px">On Sensor Kalibrasyonu</div>
  <div style="font-size:10px;color:#73726c;margin-bottom:8px">On sensoru zemine tut, kaydet</div>
  <div style="display:grid;grid-template-columns:1fr 1fr;gap:6px;margin-bottom:8px">
    <button onclick="s('FCALIB_0')" style="padding:8px 0;border-radius:7px;font-size:11px;border:.5px solid #c8a87a;background:#2a2018;color:#c8a87a;cursor:pointer">Mukavva</button>
    <button onclick="s('FCALIB_1')" style="padding:8px 0;border-radius:7px;font-size:11px;border:.5px solid #2ecc40;background:#102010;color:#2ecc40;cursor:pointer">Yesil (5p)</button>
    <button onclick="s('FCALIB_2')" style="padding:8px 0;border-radius:7px;font-size:11px;border:.5px solid #378add;background:#101a2a;color:#378add;cursor:pointer">Mavi (3p)</button>
    <button onclick="s('FCALIB_3')" style="padding:8px 0;border-radius:7px;font-size:11px;border:.5px solid #e04040;background:#2a1010;color:#e04040;cursor:pointer">Kirmizi (2p)</button>
  </div>
  <button onclick="if(confirm('On kalibrasyon silinsin mi?'))s('FCALIB_CLR')" style="width:100%;padding:6px 0;border-radius:7px;font-size:11px;border:.5px solid #73726c;background:#2a2a28;color:#73726c;cursor:pointer">On Sifirla</button>
  <div id="fcalib-msg" style="font-size:11px;color:#1d9e75;margin-top:8px;text-align:center;min-height:14px"></div>
</div>

<div class="log-t">Görev geçmişi</div>
<div id="log"></div>
<div class="conn"><span class="dot" id="dot"></span><span id="ct">Bağlanıyor...</span></div>

<script>
var ws,last='',isAuto=false;
function connect(){
  ws=new WebSocket('ws://'+location.hostname+'/ws');
  ws.onopen=function(){document.getElementById('dot').classList.add('on');document.getElementById('ct').textContent='Baglandi';addLog('Baglandi');};
  ws.onclose=function(){document.getElementById('dot').classList.remove('on');document.getElementById('ct').textContent='Kesildi...';setTimeout(connect,2000);};
  ws.onmessage=function(e){
    try{
      var d=JSON.parse(e.data);
      if(d.status&&d.status!='')document.getElementById('sv').textContent=d.status;
      if(d.score!==undefined)document.getElementById('scv').textContent=d.score;
      if(d.log)addLog(d.log);

      if(d.zone!==undefined){
        var colors={bilinmiyor:'#3a3a38','mukavva-baslangic':'#c8a87a','yesil-5puan':'#2ecc40','mavi-3puan':'#378add','kirmizi-2puan':'#e04040'};
        var names={bilinmiyor:'Bilinmiyor','mukavva-baslangic':'Mukavva - Baslangic','yesil-5puan':'Yesil - 5 puan','mavi-3puan':'Mavi - 3 puan','kirmizi-2puan':'Kirmizi - 2 puan'};
        document.getElementById('zone-name').textContent=names[d.zone]||d.zone;
        document.getElementById('zone-ind').style.background=colors[d.zone]||'#3a3a38';
      }
      if(d.gyro_a!==undefined){
        var el=document.getElementById('gyro-angle');
        if(el)el.textContent=d.gyro_a+'°';
      }
      if(d.log&&(d.log.indexOf('kalibrelendi')!==-1||d.log.indexOf('silindi')!==-1)){
        var isOn=d.log.indexOf('On ')===0;
        var cm=document.getElementById(isOn?'fcalib-msg':'calib-msg');
        if(cm){cm.textContent=d.log;setTimeout(function(){cm.textContent='';},3000);}
      }
      if(d.log&&d.log.indexOf('Hedef Aci:')!==-1){
        var val=d.log.substring(10).trim();
        var el_val=document.getElementById('ang_val');
        var el_sld=document.getElementById('ang_slider');
        if(el_val){el_val.textContent=val+'°';}
        if(el_sld){el_sld.value=parseFloat(val);}
      }
      if(d.rgb_r!==undefined){
        document.getElementById('zone-swatch').style.background='rgb('+d.rgb_r+','+d.rgb_g+','+d.rgb_b+')';
        document.getElementById('side-swatch').style.background='rgb('+d.rgb_r+','+d.rgb_g+','+d.rgb_b+')';
        document.getElementById('side-rgb').textContent='R:'+d.rgb_r+' G:'+d.rgb_g+' B:'+d.rgb_b;
      }
      if(d.frgb_r!==undefined){
        document.getElementById('front-swatch').style.background='rgb('+d.frgb_r+','+d.frgb_g+','+d.frgb_b+')';
        document.getElementById('front-rgb').textContent='R:'+d.frgb_r+' G:'+d.frgb_g+' B:'+d.frgb_b;
      }
    }catch(err){}
  };
}
function s(cmd){
  if(cmd===last&&['F','B','L','R'].indexOf(cmd)===-1&&cmd!=='S'){}
  last=cmd;
  if(ws&&ws.readyState===1)ws.send(cmd);
}
function setMode(m){
  isAuto=m==='AUTO';
  document.getElementById('mpanel').classList.toggle('hidden',isAuto);
  document.getElementById('apanel').classList.toggle('hidden',!isAuto);
  document.getElementById('bm').classList.toggle('on',!isAuto);
  document.getElementById('ba').classList.toggle('on',isAuto);
  s('MODE_'+m);
}
function fire(){
  var b=document.getElementById('fb');
  b.disabled=true;b.textContent='Atiliyor...';s('FIRE');
  setTimeout(function(){b.disabled=false;b.textContent='ATES ET';addLog('Atis tamamlandi');},2200);
}
function addLog(m){
  var el=document.getElementById('log'),p=document.createElement('p');
  var t=new Date().toLocaleTimeString('tr-TR',{hour:'2-digit',minute:'2-digit',second:'2-digit'});
  p.textContent='['+t+'] '+m;el.appendChild(p);el.scrollTop=el.scrollHeight;
}
document.addEventListener('keydown',function(e){if(isAuto||e.repeat)return;var m={ArrowUp:'F',ArrowDown:'B',ArrowLeft:'L',ArrowRight:'R',' ':'S'};if(m[e.key]){e.preventDefault();s(m[e.key]);}});
document.addEventListener('keyup',function(e){if(isAuto)return;var m={ArrowUp:'F',ArrowDown:'B',ArrowLeft:'L',ArrowRight:'R'};if(m[e.key])s('S');});
connect();
</script>
</body></html>
)rawliteral";

void handleBasketHit();  // forward declaration
// ── Broadcast ─────────────────────────────────────────────────
void broadcast(const String& status, int sc, const String& logMsg = "") {
    String j = "{\"status\":\"" + status
             + "\",\"score\":"  + String(sc)
             + ",\"zone\":\""   + String(zoneKey(g_zone)) + "\""
             + ",\"rgb_r\":"    + String(g_rgb_r)
             + ",\"rgb_g\":"    + String(g_rgb_g)
             + ",\"rgb_b\":"    + String(g_rgb_b)
             + ",\"frgb_r\":"   + String(g_frgb_r)
             + ",\"frgb_g\":"   + String(g_frgb_g)
             + ",\"frgb_b\":"   + String(g_frgb_b)
             + ",\"gyro_a\":"   + String(g_gyro_angle, 1);
    if (logMsg.length()) j += ",\"log\":\"" + logMsg + "\"";
    j += "}";
    ws.textAll(j);
}

void handleBasketHit() {
    int addPoint = 0;
    String zoneName = String(zoneKey(g_zone));

    if (g_zone == 2) {
        addPoint = 5;   // yesil-5puan
    }
    else if (g_zone == 3) {
        addPoint = 3;   // mavi-3puan
    }
    else if (g_zone == 4) {
        addPoint = 2;   // kirmizi-2puan
    } 
    else {
        addPoint = 0;   // bilinmiyor veya baslangic
    }

    if (addPoint > 0) {
        score += addPoint;
        sm.score = score;

        String logMsg = "Top Basket Oldu! Zone: " + zoneName + " +" + String(addPoint) + " puan";
        Serial.println(logMsg);
        broadcast("Basket! +" + String(addPoint), score, logMsg);
    } 
    else {
        String logMsg = "Top Basket Oldu! Fakat zone bilinmiyor, puan eklenmedi.";
        Serial.println(logMsg);
        broadcast("Basket algilandi", score, logMsg);
    }
}

// ── Komut işleyici ────────────────────────────────────────────
void handleCommand(const String& cmd) {
    if (cmd.startsWith("MODE") || cmd.startsWith("AUTO")) Serial.println("CMD: " + cmd);

    if (cmd == "GYRO_RESET") {
        gyro.resetAngle();
        g_gyro_angle = 0;
        Serial.println("[GYRO] Sifirlandi");
        broadcast("Jiro sifirlandi", score);
        return;
    }
    if (cmd == "RESET") {
        broadcast("Resetleniyor...", score);
        delay(500);
        ESP.restart();
        return;
    }

    if (mode == AUTO) {
        if      (cmd == "AUTO_STOP")   { sm.stop(); mode = MANUAL; broadcast("Durduruldu", score); }
        else if (cmd == "SCORE_ADD")   { score++; broadcast("Sayi! "+String(score), score, "Manuel puan"); }
        else if (cmd == "SCORE_RESET") { score=0; sm.score=0; broadcast("Sifir", 0, "Skor sifirlandı"); }
        else if (cmd == "AUTO_START")  {
            Serial.println("SM START cagriliyor");
            sm.score = score;
            sm.start();
            broadcast("Gorev basladi", score, "Otonom basladi");
        }
        return;
    }
    if      (cmd=="F") { motors.forward(manualSpeed);   broadcast("Ileri", score); }
    else if (cmd=="B") { motors.backward(manualSpeed);  broadcast("Geri",  score); }
    else if (cmd=="L") { motors.turnLeft(manualSpeed);  broadcast("Sola",  score); }
    else if (cmd=="R") { motors.turnRight(manualSpeed); broadcast("Saga",  score); }
    else if (cmd=="S") { motors.stop();                 broadcast("Durdu", score); }
    else if (cmd=="FIRE") {
        if (catapult.isReady()) {
            motors.stop();
            catapult.fireAsync();
            broadcast("Ates ediliyor", score, "Mancınak tetiklendi");
        }
    }
    else if (cmd.startsWith("SR")) {
    int val = cmd.substring(2).toInt();
    g_servo1_angle = val;
    g_servo2_angle = val;  // Aynı açı — her ikisi de aynı yönde
    catapult._servo1.write(g_servo1_angle);
    catapult._servo2.write(g_servo2_angle);
    Serial.printf("Servo: %d / %d\n", g_servo1_angle, g_servo2_angle);
}
    else if (cmd == "SERVO_TEST") {
        catapult.fireAsync();
        broadcast("Servo test", score, "Ates!");
    }
    else if (cmd == "SERVO_READY") {
        catapult._servo1.write(g_servo1_angle);
        catapult._servo2.write(g_servo2_angle);
        broadcast("Servo hazir", score, "Hazirlik pozisyonu");
    }
    else if (cmd=="SCORE_ADD")   { score++; broadcast("Sayi! "+String(score), score, "Puan: "+String(score)); }
    else if (cmd=="SCORE_RESET") { score=0; broadcast("Sifir", 0, "Skor sifirlandı"); }
    else if (cmd.startsWith("V")) { manualSpeed=(uint8_t)cmd.substring(1).toInt(); }
    else if (cmd.startsWith("SET_ANGLE_")) {
        g_target_angle = cmd.substring(10).toFloat();
        sm.turnTargetAngle = g_target_angle;
        
        Preferences prefs;
        prefs.begin("basketbot", false);
        prefs.putFloat("tgt_angle", g_target_angle);
        prefs.end();
        
        Serial.printf("[CONFIG] Hedef aci guncellendi: %.1f\n", g_target_angle);
        broadcast("Hedef Aci: " + String(g_target_angle), score, "Aci kaydedildi");
        return;
    }
    else if (cmd=="MODE_AUTO")   { mode = AUTO;   Serial.println("MODE_AUTO alindi - mod degisti"); broadcast("Otonom hazir", score, "Manuel->Otonom"); }
    else if (cmd=="MODE_MANUAL") { mode = MANUAL; motors.stop(); broadcast("Manuel", score, "Otonom->Manuel"); }
    else if (cmd.startsWith("FCALIB_")) {
        RGB frgb = {g_frgb_r, g_frgb_g, g_frgb_b};
        if (cmd == "FCALIB_CLR") { frontSensor.clearCalibration(); broadcast("On kalibrasyon silindi", score, "On kalibrasyon silindi"); }
        else if (cmd == "FCALIB_0") { frontSensor.setRef(0, frgb.r, frgb.g, frgb.b); broadcast("On Mukavva kalibrelendi", score, "On Mukavva kalibrelendi"); }
        else if (cmd == "FCALIB_1") { frontSensor.setRef(1, frgb.r, frgb.g, frgb.b); broadcast("On Yesil kalibrelendi", score, "On Yesil kalibrelendi"); }
        else if (cmd == "FCALIB_2") { frontSensor.setRef(2, frgb.r, frgb.g, frgb.b); broadcast("On Mavi kalibrelendi", score, "On Mavi kalibrelendi"); }
        else if (cmd == "FCALIB_3") { frontSensor.setRef(3, frgb.r, frgb.g, frgb.b); broadcast("On Kirmizi kalibrelendi", score, "On Kirmizi kalibrelendi"); }
        return;
    }
    else if (cmd.startsWith("CALIB_")) {
        if (cmd == "CALIB_CLR") {
            colorSensor.clearCalibration();
            broadcast("Kalibrasyon silindi", score, "Kalibrasyon silindi");
            return;
        }
        RGB rgb = {g_rgb_r, g_rgb_g, g_rgb_b};
        if (cmd == "CALIB_0") {
            colorSensor.setRef(0, rgb.r, rgb.g, rgb.b);
            g_calib_status = "Mukavva kalibrelendi";
        } else if (cmd == "CALIB_1") {
            colorSensor.setRef(1, rgb.r, rgb.g, rgb.b);
            g_calib_status = "Yesil kalibrelendi";
        } else if (cmd == "CALIB_2") {
            colorSensor.setRef(2, rgb.r, rgb.g, rgb.b);
            g_calib_status = "Mavi kalibrelendi";
        } else if (cmd == "CALIB_3") {
            colorSensor.setRef(3, rgb.r, rgb.g, rgb.b);
            g_calib_status = "Kirmizi kalibrelendi";
        }
        Serial.printf("[CAL] %s R:%d G:%d B:%d\n", g_calib_status.c_str(), rgb.r, rgb.g, rgb.b);
        broadcast(g_calib_status, score, g_calib_status);
    }

}

// ── WebSocket event ───────────────────────────────────────────
void onWsEvent(AsyncWebSocket*, AsyncWebSocketClient* client,
               AwsEventType type, void*, uint8_t* data, size_t len) {
    if (type == WS_EVT_CONNECT) {
        broadcast("Baglandi", score, "Hedef Aci: " + String(g_target_angle));
        return;
    }
    if (type == WS_EVT_DISCONNECT) { motors.stop(); return; }
    if (type != WS_EVT_DATA) return;
    String cmd = "";
    for (size_t i = 0; i < len; i++) cmd += (char)data[i];
    handleCommand(cmd);
}

void wifiTask(void*) {
    WiFi.softAP(WIFI_SSID, WIFI_PASSWORD);
    ws.onEvent(onWsEvent);
    server.addHandler(&ws);
    server.on("/", HTTP_GET, [](AsyncWebServerRequest* req) {
        req->send(200, "text/html", HTML);
    });
    server.on("/basket", HTTP_GET, [](AsyncWebServerRequest* req) {
        handleBasketHit();
        req->send(200, "text/plain", "BASKET_OK");
    });
    server.begin();
    Serial.println("AP: " + String(WIFI_SSID) + " -> 192.168.4.1");
    for (;;) { ws.cleanupClients(); vTaskDelay(10 / portTICK_PERIOD_MS); }
}

// ── Core 1: Robot ─────────────────────────────────────────────
void robotTask(void*) {
    motors.begin();
    catapult.begin();
    us.begin();
    colorSensor.begin();
    frontSensor.begin(TCS2_S0, TCS2_S1, TCS2_S2, TCS2_S3, TCS2_OUT, "tcs2");
    lineSensor.begin();

    gyro.begin();

    // Flash hafızasından kayıtlı açıyı yükle
    Preferences prefs;
    prefs.begin("basketbot", true);
    g_target_angle = prefs.getFloat("tgt_angle", -20.0f);
    prefs.end();

    sm.begin(&motors, &catapult, &colorSensor, &frontSensor, &gyro);
    sm.turnTargetAngle = g_target_angle;
    sm.onLog   = [](const String& m) { broadcast(m, score); };
    sm.onScore = [](int sc) { score = sc; broadcast("Skor: "+String(sc), sc, "Zone tamam"); };

    Serial.println("Robot hazir");
    unsigned long lastSensor = 0;

    for (;;) {
        catapult.tick();
        
        if (mode == AUTO) {
            // Cliff sensor safety halt (Masa kenarından düşme koruması)
            if (lineSensor.isEdge()) {
                sm.stop();
                mode = MANUAL;
                motors.stop();
                broadcast("ACIL DURUM: Kenar algilandi!", score, "Kenar algilandi!");
            } else {
                sm.tick();
            }
        }

        // Her 300ms sensörleri oku ve UI'a gönder
        if (millis() - lastSensor > 300) {
            lastSensor = millis();
            gyro.update();  // ← bunu ekle
            Serial.printf("[GYRO RAW] angle:%.1f\n", gyro.angle);
            RGB rgb = colorSensor.readRGB();
            g_rgb_r = rgb.r;
            g_rgb_g = rgb.g;
            g_rgb_b = rgb.b;
            RGB frgb = frontSensor.readRGB();
            g_frgb_r = frgb.r;
            g_frgb_g = frgb.g;
            g_frgb_b = frgb.b;
            Zone z = colorSensor.detectZone();
            g_zone = (z == ZONE_START) ? 1 : (z == ZONE_5) ? 2 : (z == ZONE_3) ? 3 : (z == ZONE_2) ? 4 : 0;
            g_gyro_angle = gyro.angle;
            Serial.printf("R:%d G:%d B:%d Zone:%d\n", g_rgb_r, g_rgb_g, g_rgb_b, g_zone);
            broadcast("", score);
        }

        vTaskDelay(20 / portTICK_PERIOD_MS);
    }
}

// ── Setup & Loop ──────────────────────────────────────────────
void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("=== BasketBot ===");
    xTaskCreatePinnedToCore(wifiTask,  "WiFi",  8192, NULL, 1, NULL, 0);
    xTaskCreatePinnedToCore(robotTask, "Robot", 8192, NULL, 2, NULL, 1);
}

void loop() { vTaskDelay(1000 / portTICK_PERIOD_MS); }