/*

  ESP32-ArtNet-to-DMX (+ RDM Extension)

  Receives 2 ArtNet universes via WiFi and outputs them as
  2 physical DMX universes.

  Based on the DMX_write sketch by Mitch Weisbord (https://github.com/someweisguy/esp_dmx)
  and on ArtNetWifiNeoPixel sketch by rstephan (https://github.com/rstephan/ArtnetWifi)

  Original: 2023 - Emanuele Signoretta (https://github.com/signorettae/ESP32-ArtNet-to-DMX)
  Optimized & RDM Extension: 2026

  ─────────────────────────────────────────────────────────────────
  WIFI MODE SELECTION:

  On EVERY first boot (or after reset), the device starts a
  password-free Captive Portal AP named "ESP-ArtNet-XXYYZZ".
  Connect to it and you will be redirected (or navigate to
  http://192.168.4.1) to choose:

    • WIFI_MODE_STA  – Connect to an existing WiFi network.
                       Enter SSID + password in the portal.

    • WIFI_MODE_AP   – ESP32 acts as its own Access Point.
                       No external router needed.
                       ArtNet controllers connect directly.
                       Fixed IP: 192.168.4.1

  The choice is stored in NVS (Preferences). To change it later,
  press the BOOT button for > 3 s while the device is running,
  or send "reset-wifi\n" via Serial. The device will reboot into
  the Captive Portal again.

  DEVICE PASSWORD (min. 8 characters, set in the portal):
    • protects OTA updates (ArduinoOTA, port 3232). Without a
      password OTA is switched off.
    • is the WiFi password of the access point in WIFI_MODE_AP.
  Serial: "set-password <password>" changes it, then reboot.

  If the WiFi connection fails (router off, power cut) the stored
  settings are kept and the device tries again; the portal opens
  automatically only if the network was never reached after the
  setup (e.g. wrong password typed).

*/

#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <ESPmDNS.h>
#include <WiFiUdp.h>
#include <ArduinoOTA.h>
#include <esp_dmx.h>
#include <rdm/controller.h>
#include "ArtnetWifi.h"

// ═══════════════════════════════════════════════════════════════
//  RUNTIME WIFI MODE  (stored in NVS, not a compile-time #define)
// ═══════════════════════════════════════════════════════════════
#define MODE_CAPTIVE 0
#define MODE_STA     1
#define MODE_AP      2

// ═══════════════════════════════════════════════════════════════
//  HARDWARE CONFIGURATION – adapt to your wiring
// ═══════════════════════════════════════════════════════════════

// GPIO used to force Captive Portal on long-press (active LOW, internal pull-up)
// Set to -1 to disable the button feature
#define RESET_WIFI_PIN 0   // BOOT button on most DevKit boards

// DMX pins Port A
const int transmitPinA = 17;
const int receivePinA  = 16;
const int enablePinA   = 4;

// DMX pins Port B
const int transmitPinB = 21;
const int receivePinB  = 22;
const int enablePinB   = 19;

// ArtNet universe offset
const int startUniverse = 0;
const int maxUniverses  = 2;

// RDM discovery interval (ms)
const unsigned long RDM_DISCOVERY_INTERVAL = 15000;
// The discovery uses the DMX line for a while (DMX output pauses, ArtNet frames queue up),
// so it only runs when no ArtNet frame came for this time (ms). Serial "rdm-discover" runs it at once.
const unsigned long RDM_DISCOVERY_IDLE = 10000;

// Maximum RDM devices per port
const int RDM_MAX_DEVICES = 32;

// AP fixed IP (used in MODE_AP and Captive Portal)
const IPAddress AP_IP(192, 168, 4, 1);
const IPAddress AP_SUBNET(255, 255, 255, 0);

// ═══════════════════════════════════════════════════════════════
//  DATA STRUCTURES
// ═══════════════════════════════════════════════════════════════

struct RdmDevice {
  rdm_uid_t uid;
  uint16_t  dmxAddress;
  uint8_t   footprint;
  uint16_t  subDeviceCount;
  char      swVersion[33];
  bool      active;
};

RdmDevice rdmDevicesA[RDM_MAX_DEVICES];
RdmDevice rdmDevicesB[RDM_MAX_DEVICES];
int rdmCountA = 0;
int rdmCountB = 0;

// ═══════════════════════════════════════════════════════════════
//  GLOBAL STATE
// ═══════════════════════════════════════════════════════════════

Preferences prefs;

dmx_port_t dmxPortA = 1;
dmx_port_t dmxPortB = 2;

volatile byte dataA[DMX_PACKET_SIZE];
volatile byte dataB[DMX_PACKET_SIZE];
volatile bool dmxUpdateA = false;
volatile bool dmxUpdateB = false;

ArtnetWifi artnet;

unsigned long lastRdmDiscovery = 0;
unsigned long lastArtnetFrame = 0;
volatile uint32_t artnetFramesA = 0;   // ArtNet frames per output, for the status page
volatile uint32_t artnetFramesB = 0;
bool rdmInitDone = false;
bool rdmDiscoverNow = false;

uint8_t wifiMode = 255;   // read from NVS once in setup(), not in every loop pass

char dynamicName[32] = "ESP-ArtNet-XXXXXX";

// ═══════════════════════════════════════════════════════════════
//  NVS HELPERS
// ═══════════════════════════════════════════════════════════════

uint8_t loadWifiMode() {
  prefs.begin("wificonf", true);
  uint8_t m = prefs.getUChar("mode", 255);
  prefs.end();
  return m;
}

void saveWifiMode(uint8_t mode) {
  prefs.begin("wificonf", false);
  prefs.putUChar("mode", mode);
  prefs.end();
}

void saveStaCredentials(const String& ssid, const String& pw) {
  prefs.begin("wificonf", false);
  prefs.putString("ssid", ssid);
  prefs.putString("pw", pw);
  prefs.end();
}

String loadStaSsid() {
  prefs.begin("wificonf", true);
  String s = prefs.getString("ssid", "");
  prefs.end();
  return s;
}

String loadStaPassword() {
  prefs.begin("wificonf", true);
  String s = prefs.getString("pw", "");
  prefs.end();
  return s;
}

// device password: OTA and the access point in WIFI_MODE_AP (min. 8 characters, WPA2)
String loadDevicePassword() {
  prefs.begin("wificonf", true);
  String s = prefs.getString("devpw", "");
  prefs.end();
  return s.length() >= 8 ? s : String();
}

void saveDevicePassword(const String& pw) {
  prefs.begin("wificonf", false);
  prefs.putString("devpw", pw);
  prefs.end();
}

// true once the stored network was reached: from then on a failed connect keeps the settings
bool loadStaVerified() {
  prefs.begin("wificonf", true);
  bool v = prefs.getBool("verified", false);
  prefs.end();
  return v;
}

void saveStaVerified(bool v) {
  prefs.begin("wificonf", false);
  prefs.putBool("verified", v);
  prefs.end();
}

void clearWifiConfig() {
  prefs.begin("wificonf", false);
  prefs.clear();
  prefs.end();
}

// ═══════════════════════════════════════════════════════════════
//  CAPTIVE PORTAL
// ═══════════════════════════════════════════════════════════════

WebServer portalServer(80);
DNSServer dnsServer;

static const char PORTAL_HTML[] PROGMEM = R"rawhtml(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>ESP32 ArtNet – WiFi Setup</title>
<style>
  *{box-sizing:border-box;margin:0;padding:0}
  body{font-family:system-ui,sans-serif;background:#111;color:#eee;
       display:flex;justify-content:center;align-items:center;min-height:100vh;padding:16px}
  .card{background:#1e1e1e;border:1px solid #333;border-radius:12px;
        padding:32px;width:100%;max-width:420px}
  h1{font-size:1.25rem;margin-bottom:4px;color:#fff}
  .sub{color:#888;font-size:.85rem;margin-bottom:24px}
  label{display:block;font-size:.85rem;color:#aaa;margin-bottom:4px;margin-top:14px}
  input,select{width:100%;padding:10px 12px;background:#2a2a2a;border:1px solid #444;
               border-radius:8px;color:#eee;font-size:1rem}
  input:focus,select:focus{outline:none;border-color:#4f98a3}
  button{margin-top:24px;width:100%;padding:12px;background:#01696f;color:#fff;
         border:none;border-radius:8px;font-size:1rem;cursor:pointer}
  button:hover{background:#0c4e54}
  .hint{color:#888;font-size:.8rem;margin-top:6px}
  #nets{margin-top:8px;max-height:220px;overflow-y:auto}
  .net{display:flex;justify-content:space-between;width:100%;margin:4px 0 0;padding:10px 12px;
       background:#2a2a2a;border:1px solid #444;border-radius:8px;color:#eee;font-size:.95rem;text-align:left}
  .net:hover,.net.sel{border-color:#4f98a3;background:#22393b}
  .net span{color:#888;font-size:.8rem;white-space:nowrap;margin-left:8px}
  .show{display:flex;align-items:center;gap:8px;margin-top:10px;color:#aaa;font-size:.85rem}
  .show input{width:auto}
</style>
</head>
<body>
<div class="card">
  <h1>ESP32 ArtNet &#8594; DMX</h1>
  <p class="sub">WiFi Configuration &mdash; <span id="dn"></span></p>
  <form method="POST" action="/save">
    <label for="modeSelect">WiFi Mode</label>
    <select name="mode" id="modeSelect" onchange="toggleSta()">
      <option value="sta">Join my WiFi (Station)</option>
      <option value="ap">Own WiFi, no router (Access Point)</option>
    </select>
    <div id="staFields">
      <label for="ssid">Network (SSID)</label>
      <div id="nets"><p class="hint">Searching for networks &hellip;</p></div>
      <input type="text" name="ssid" id="ssid" autocomplete="off" placeholder="or type the name" style="margin-top:8px">
      <label for="pw">WiFi password</label>
      <input type="password" name="pw" id="pw" autocomplete="off" placeholder="(leave blank if open network)">
    </div>
    <label for="devpw">Device password (OTA update, access point)</label>
    <input type="password" name="devpw" id="devpw" minlength="8" maxlength="63" autocomplete="new-password" placeholder="min. 8 characters">
    <p class="hint" id="devhint"></p>
    <label class="show"><input type="checkbox" onchange="showPw(this.checked)"> Show passwords</label>
    <button type="submit">Save &amp; Restart</button>
  </form>
</div>
<script>
  var hasDevPw=%HASDEVPW%;
  document.getElementById('dn').textContent='%DEVNAME%';
  var dp=document.getElementById('devpw');
  if(hasDevPw){dp.placeholder='saved, leave empty to keep it';
    document.getElementById('devhint').textContent='A device password is set. Type a new one only to change it.';}
  else dp.required=true;
  function toggleSta(){
    var s=document.getElementById('modeSelect').value==='sta';
    document.getElementById('staFields').style.display=s?'':'none';
    document.getElementById('ssid').required=s;
  }
  function showPw(on){['pw','devpw'].forEach(function(i){document.getElementById(i).type=on?'text':'password';});}
  function esc(t){return String(t).replace(/[&<>"']/g,function(c){return '&#'+c.charCodeAt(0)+';';});}
  function pick(b,n){document.getElementById('ssid').value=n;
    [].forEach.call(document.querySelectorAll('.net'),function(x){x.classList.remove('sel');});
    b.classList.add('sel');document.getElementById('pw').focus();}
  function scan(tries){
    fetch('/scan').then(function(r){return r.json();}).then(function(d){
      if(d.running){if(tries>0)setTimeout(function(){scan(tries-1);},1500);return;}
      var el=document.getElementById('nets');
      if(!d.nets.length){el.innerHTML='<p class="hint">No networks found. Type the name below.</p>';return;}
      el.innerHTML='';
      d.nets.forEach(function(n){
        var b=document.createElement('button');b.type='button';b.className='net';
        b.innerHTML=esc(n.ssid)+'<span>'+(n.rssi>-60?'strong':n.rssi>-75?'good':'weak')+(n.lock?' &#128274;':'')+'</span>';
        b.onclick=function(){pick(b,n.ssid);};el.appendChild(b);});
    }).catch(function(){document.getElementById('nets').innerHTML='<p class="hint">Network list not available. Type the name below.</p>';});
  }
  toggleSta();scan(10);
</script>
</body>
</html>
)rawhtml";

static const char SAVED_HTML[] PROGMEM = R"rawhtml(
<!DOCTYPE html>
<html lang="en">
<head><meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Saved</title>
<style>body{font-family:system-ui,sans-serif;background:#111;color:#eee;
display:flex;justify-content:center;align-items:center;min-height:100vh;padding:16px}
div{max-width:420px}h1{font-size:1.4rem;margin-bottom:8px;text-align:center}p{color:#aaa;margin:10px 0;line-height:1.4}
b{color:#eee}</style></head>
<body><div><h1>&#10003; Settings saved</h1><p style="text-align:center">The device is restarting&#8230;</p>
%NEXT%
<p>To change these settings later, hold the <b>BOOT</b> button for 3 seconds while the device is running: this setup page opens again.</p></div></body>
</html>
)rawhtml";

void handlePortalRoot() {
  String page = FPSTR(PORTAL_HTML);
  page.replace("%DEVNAME%", String(dynamicName));
  page.replace("%HASDEVPW%", loadDevicePassword().length() ? "true" : "false");
  portalServer.send(200, "text/html", page);
}

// network list for the setup page: {"running":true} while the scan is busy
void handlePortalScan() {
  int n = WiFi.scanComplete();
  if (n == WIFI_SCAN_RUNNING) { portalServer.send(200, "application/json", "{\"running\":true}"); return; }
  if (n < 0) { WiFi.scanNetworks(true); portalServer.send(200, "application/json", "{\"running\":true}"); return; }
  String json = "{\"running\":false,\"nets\":[";
  int shown = 0;
  for (int i = 0; i < n && shown < 20; i++) {
    String ssid = WiFi.SSID(i);
    if (!ssid.length()) continue;
    bool dup = false;                                    // one entry per name, the strongest comes first
    for (int j = 0; j < i; j++) if (WiFi.SSID(j) == ssid) { dup = true; break; }
    if (dup) continue;
    ssid.replace("\\", "\\\\"); ssid.replace("\"", "\\\"");
    if (shown++) json += ',';
    json += "{\"ssid\":\"" + ssid + "\",\"rssi\":" + String(WiFi.RSSI(i)) +
            ",\"lock\":" + (WiFi.encryptionType(i) == WIFI_AUTH_OPEN ? "false" : "true") + "}";
  }
  json += "]}";
  WiFi.scanDelete();
  WiFi.scanNetworks(true);                               // fresh list for the next request
  portalServer.send(200, "application/json", json);
}

void handlePortalSave() {
  String mode = portalServer.arg("mode");
  String ssid = portalServer.arg("ssid");
  String pw   = portalServer.arg("pw");
  String devpw = portalServer.arg("devpw");

  if (devpw.length() == 0 && loadDevicePassword().length()) devpw = loadDevicePassword();   // empty = keep
  if (devpw.length() < 8 || devpw.length() > 63) {
    portalServer.send(400, "text/plain", "Device password: 8 to 63 characters");
    return;
  }
  saveDevicePassword(devpw);
  saveStaVerified(false);

  if (mode == "ap") {
    saveWifiMode(MODE_AP);
  } else {
    saveStaCredentials(ssid, pw);
    saveWifiMode(MODE_STA);
  }

  // tell how to reach the device after the restart
  String page = FPSTR(SAVED_HTML);
  String next;
  if (mode == "ap") {
    next = "<p>Connect to the WiFi <b>" + String(dynamicName) + "</b> with the device password. "
           "Send ArtNet to <b>192.168.4.1</b>, the status page is <b>http://192.168.4.1</b>.</p>";
  } else {
    String n = ssid; n.replace("<", "&lt;");
    next = "<p>The device now joins <b>" + n + "</b>. Reconnect this phone or computer to that network. "
           "Its status page is then <b>http://" + String(dynamicName) + ".local</b>; its IP address is also shown in your router. "
           "ArtNet controllers find it by ArtPoll.</p>"
           "<p>If the password was wrong, this setup network <b>" + String(dynamicName) + "</b> comes back in about 20 seconds.</p>";
  }
  page.replace("%NEXT%", next);
  portalServer.send(200, "text/html", page);
  delay(1500);
  ESP.restart();
}

void handlePortalNotFound() {
  portalServer.sendHeader("Location", "http://192.168.4.1/", true);
  portalServer.send(302, "text/plain", "");
}

void runCaptivePortal() {
  Serial.println("[Captive] Starting open AP: " + String(dynamicName));

  WiFi.mode(WIFI_AP_STA);    // STA part only for the network list of the setup page
  WiFi.softAPConfig(AP_IP, AP_IP, AP_SUBNET);
  WiFi.softAP(dynamicName);  // no password = open network
  WiFi.scanNetworks(true);

  Serial.println("[Captive] AP IP: " + WiFi.softAPIP().toString());

  dnsServer.setErrorReplyCode(DNSReplyCode::NoError);
  dnsServer.start(53, "*", AP_IP);

  portalServer.on("/",      HTTP_GET,  handlePortalRoot);
  portalServer.on("/save",  HTTP_POST, handlePortalSave);
  portalServer.on("/scan",  HTTP_GET,  handlePortalScan);
  portalServer.onNotFound(handlePortalNotFound);
  portalServer.begin();

  Serial.println("[Captive] Portal ready – connect to AP and open http://192.168.4.1");

  // Block until the user saves (handlePortalSave calls ESP.restart())
  while (true) {
    dnsServer.processNextRequest();
    portalServer.handleClient();
  }
}

// ═══════════════════════════════════════════════════════════════
//  STATUS PAGE (normal operation, read only)
// ═══════════════════════════════════════════════════════════════
// http://<name>.local/ or the IP: network, ArtNet frames per output, RDM devices.
// Read only: nothing on it changes the device, so it needs no password.

static const char STATUS_HTML[] PROGMEM = R"rawhtml(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>ESP32 ArtNet – Status</title>
<style>
  *{box-sizing:border-box;margin:0;padding:0}
  body{font-family:system-ui,sans-serif;background:#111;color:#eee;padding:16px}
  .wrap{max-width:900px;margin:0 auto}
  h1{font-size:1.25rem;margin-bottom:4px}
  .sub{color:#888;font-size:.85rem;margin-bottom:16px}
  .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(260px,1fr));gap:12px;margin-bottom:12px}
  .card{background:#1e1e1e;border:1px solid #333;border-radius:12px;padding:16px}
  h2{font-size:1rem;margin-bottom:10px;color:#fff}
  .row{display:flex;justify-content:space-between;gap:12px;padding:4px 0;border-bottom:1px solid #2a2a2a;font-size:.9rem}
  .row:last-child{border-bottom:none}
  .row span:first-child{color:#aaa}
  .big{font-size:1.6rem;font-weight:600}
  .ok{color:#4caf50}.idle{color:#888}.warn{color:#ff9800}
  table{width:100%;border-collapse:collapse;font-size:.85rem}
  th,td{text-align:left;padding:6px 4px;border-bottom:1px solid #2a2a2a}
  th{color:#aaa;font-weight:500}
  .hint{color:#888;font-size:.8rem;margin-top:10px;line-height:1.5}
  code{background:#2a2a2a;padding:1px 4px;border-radius:4px}
  @media(max-width:520px){table thead{display:none}table,tbody,tr,td{display:block}tr{border:1px solid #333;border-radius:8px;margin-bottom:8px;padding:4px 8px}
    td{display:flex;justify-content:space-between;border-bottom:none;padding:3px 0}td::before{content:attr(data-l);color:#aaa}}
</style>
</head>
<body><div class="wrap">
<h1 translate="no" id="name">ESP32 ArtNet</h1>
<p class="sub">ArtNet to DMX, status (updates every 2 seconds)</p>
<div class="grid">
  <div class="card"><h2>Output A</h2><div class="big" id="a">–</div><div class="row"><span>Universe</span><span id="ua" translate="no"></span></div><div class="row"><span>Frames</span><span id="fa" translate="no"></span></div></div>
  <div class="card"><h2>Output B</h2><div class="big" id="b">–</div><div class="row"><span>Universe</span><span id="ub" translate="no"></span></div><div class="row"><span>Frames</span><span id="fb" translate="no"></span></div></div>
  <div class="card"><h2>Network</h2><div id="net"></div></div>
</div>
<div class="card"><h2>RDM devices</h2><div id="rdm"><p class="hint">Loading ...</p></div>
<p class="hint">The search runs every 15 seconds while no ArtNet arrives, so it does not disturb a running show.</p></div>
<p class="hint">Change the WiFi: hold the BOOT button for 3 seconds, then connect to the network <code id="ap" translate="no"></code> and open <code>192.168.4.1</code>.
Firmware update over the network: Arduino IDE or <code>espota</code>, with the device password<span id="ota"></span>.</p>
</div>
<script>
var last=null;
function esc(t){return String(t).replace(/[&<>"']/g,function(c){return '&#'+c.charCodeAt(0)+';';});}
function dur(s){if(s<60)return s+' s';var d=Math.floor(s/86400),h=Math.floor(s%86400/3600),m=Math.floor(s%3600/60);return d?d+' d '+h+' h':h?h+' h '+m+' min':m+' min '+(s%60)+' s';}
function row(k,v){return '<div class="row"><span>'+k+'</span><span translate="no">'+v+'</span></div>';}
function rate(k,d,t){if(!last)return '–';var dt=(t-last.t)/1000;var f=(d[k]-last.d[k])/dt;return f>0.05?'<span class="ok">'+f.toFixed(1)+' /s</span>':'<span class="idle">no data</span>';}
function load(){fetch('/status.json',{cache:'no-store'}).then(function(r){return r.json();}).then(function(d){
  var t=Date.now();
  document.getElementById('name').textContent=d.name;document.getElementById('ap').textContent=d.name;
  document.getElementById('a').innerHTML=rate('framesA',d,t);document.getElementById('b').innerHTML=rate('framesB',d,t);
  document.getElementById('ua').textContent=d.universeA;document.getElementById('ub').textContent=d.universeB;
  document.getElementById('fa').textContent=d.framesA;document.getElementById('fb').textContent=d.framesB;
  document.getElementById('net').innerHTML=row('Mode',d.mode)+(d.ssid?row('WiFi',esc(d.ssid)+' ('+d.rssi+' dBm)'):'')+row('IP',d.ip)+
    (d.mode=='network'?row('Name',esc(d.name)+'.local'):'')+row('Last ArtNet',d.lastFrame<0?'never':dur(Math.floor(d.lastFrame/1000))+' ago')+row('Uptime',dur(d.uptime))+row('Free memory',Math.round(d.heap/1024)+' KB');
  document.getElementById('ota').textContent=d.ota?'':' (not set yet: Serial "set-password <pw>" or the setup portal)';
  document.getElementById('rdm').innerHTML=d.rdm.length?'<table><thead><tr><th>Output</th><th>UID</th><th>DMX address</th><th>Channels</th><th>Software</th><th>State</th></tr></thead><tbody>'+
    d.rdm.map(function(x){return '<tr><td data-l="Output">'+x.port+'</td><td data-l="UID" translate="no">'+x.uid+'</td><td data-l="DMX address" translate="no">'+x.addr+'</td><td data-l="Channels" translate="no">'+x.footprint+'</td><td data-l="Software" translate="no">'+esc(x.sw)+'</td><td data-l="State">'+(x.active?'<span class="ok">online</span>':'<span class="warn">offline</span>')+'</td></tr>';}).join('')+'</tbody></table>'
    :'<p class="hint">No RDM devices found.</p>';
  last={t:t,d:d};
}).catch(function(){document.getElementById('net').innerHTML=row('Connection','lost');});}
load();setInterval(load,2000);
</script>
</body></html>
)rawhtml";

static bool statusOta = false;   // device password set (OTA possible), read once at start

void handleStatusRoot() {
  portalServer.sendHeader("Cache-Control", "no-cache");
  portalServer.send_P(200, "text/html", STATUS_HTML);
}

static void statusRdm(String& j, const char* port, RdmDevice* devices, int count, bool& first) {
  for (int i = 0; i < count; i++) {
    char uid[24];
    snprintf(uid, sizeof(uid), UIDSTR, UID2STR(devices[i].uid));
    String sw;
    for (const char* c = devices[i].swVersion; *c && sw.length() < 32; c++) {
      if (*c >= 32 && *c != '"' && *c != '\\') sw += *c;   // label from the device: keep the JSON valid
    }
    j += first ? "" : ",";
    first = false;
    j += "{\"port\":\"" + String(port) + "\",\"uid\":\"" + uid + "\",\"addr\":" + String(devices[i].dmxAddress) +
         ",\"footprint\":" + String(devices[i].footprint) + ",\"sw\":\"" + sw + "\",\"active\":" + (devices[i].active ? "true" : "false") + "}";
  }
}

void handleStatusJson() {
  bool sta = wifiMode == MODE_STA;
  String ssid = sta ? WiFi.SSID() : String();
  ssid.replace("\\", "\\\\");
  ssid.replace("\"", "\\\"");
  String j;
  j.reserve(512 + 160 * (rdmCountA + rdmCountB));
  j += "{\"name\":\"" + String(dynamicName) + "\",\"mode\":\"" + (sta ? "network" : "access point") + "\"";
  j += ",\"ip\":\"" + (sta ? WiFi.localIP().toString() : WiFi.softAPIP().toString()) + "\"";
  if (sta) j += ",\"ssid\":\"" + ssid + "\",\"rssi\":" + String(WiFi.RSSI());
  j += ",\"uptime\":" + String(millis() / 1000) + ",\"heap\":" + String(ESP.getFreeHeap());
  j += ",\"lastFrame\":" + String(lastArtnetFrame ? (long)(millis() - lastArtnetFrame) : -1L);
  j += ",\"universeA\":" + String(startUniverse) + ",\"universeB\":" + String(startUniverse + 1);
  j += ",\"framesA\":" + String(artnetFramesA) + ",\"framesB\":" + String(artnetFramesB);
  j += ",\"ota\":" + String(statusOta ? "true" : "false");
  j += ",\"rdm\":[";
  bool first = true;
  statusRdm(j, "A", rdmDevicesA, rdmCountA, first);
  statusRdm(j, "B", rdmDevicesB, rdmCountB, first);
  j += "]}";
  portalServer.sendHeader("Cache-Control", "no-cache");
  portalServer.send(200, "application/json", j);
}

void startStatusServer() {
  statusOta = loadDevicePassword().length() > 0;
  portalServer.on("/",            HTTP_GET, handleStatusRoot);
  portalServer.on("/status.json", HTTP_GET, handleStatusJson);
  portalServer.onNotFound([]() { portalServer.send(404, "text/plain", "Not found"); });
  portalServer.begin();
  Serial.println("[Web] Status page on port 80");
}

// ═══════════════════════════════════════════════════════════════
//  WIFI HELPERS
// ═══════════════════════════════════════════════════════════════

bool connectWiFi(const String& ssid, const String& pw, unsigned long timeoutMs = 15000) {
  Serial.print("[WiFi] Connecting to \"" + ssid + "\"");
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(dynamicName);
  if (pw.length() > 0) {
    WiFi.begin(ssid.c_str(), pw.c_str());
  } else {
    WiFi.begin(ssid.c_str());
  }
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED) {
    if (millis() - start > timeoutMs) {
      Serial.println("\n[WiFi] Timeout!");
      return false;
    }
    Serial.print(".");
    delay(200);
  }
  Serial.println("\n[WiFi] Connected: " + WiFi.localIP().toString());
  return true;
}

// ═══════════════════════════════════════════════════════════════
//  OTA SETUP
// ═══════════════════════════════════════════════════════════════

void setupOTA() {
  String devpw = loadDevicePassword();
  if (!devpw.length()) {
    // without a password anyone in the network could flash a firmware
    Serial.println("[OTA] disabled: no device password (portal or Serial \"set-password <pw>\")");
    return;
  }
  ArduinoOTA.setPassword(devpw.c_str());
  ArduinoOTA.setHostname(dynamicName);
  ArduinoOTA.onStart([]() {
    String type = (ArduinoOTA.getCommand() == U_FLASH) ? "Sketch" : "Filesystem";
    Serial.println("OTA start: " + type);
  });
  ArduinoOTA.onEnd([]()  { Serial.println("\nOTA complete."); });
  ArduinoOTA.onProgress([](unsigned int p, unsigned int t) {
    Serial.printf("OTA: %u%%\r", p / (t / 100));
  });
  ArduinoOTA.onError([](ota_error_t e) {
    Serial.printf("OTA error [%u]\n", e);
  });
  ArduinoOTA.begin();
}

// ═══════════════════════════════════════════════════════════════
//  RDM HELPERS
//  esp_dmx 4.1.0: rdm_send_get_* returns size_t (bytes received).
//  A return value > 0 indicates success.
//  Available PIDs in controller.h:
//    product_info.h  : rdm_send_get_device_info, rdm_send_get_software_version_label
//    device_control.h: rdm_send_get_identify_device, rdm_send_set_identify_device
//    dmx_setup.h     : rdm_send_get_dmx_start_address, rdm_send_set_dmx_start_address
//  NOTE: rdm_send_get_device_label is NOT present in 4.1.0.
// ═══════════════════════════════════════════════════════════════

const char* nackReasonStr(rdm_nr_t reason) {
  switch ((uint16_t)reason) {
    case 0x0000: return "UNKNOWN_PID";
    case 0x0001: return "FORMAT_ERROR";
    case 0x0002: return "HARDWARE_FAULT";
    case 0x0003: return "PROXY_REJECT";
    case 0x0004: return "WRITE_PROTECT";
    case 0x0005: return "UNSUPPORTED_COMMAND_CLASS";
    case 0x0006: return "DATA_OUT_OF_RANGE";
    case 0x0007: return "BUFFER_FULL";
    case 0x0008: return "PACKET_SIZE_UNSUPPORTED";
    case 0x0009: return "SUB_DEVICE_OUT_OF_RANGE";
    case 0x000A: return "PROXY_BUFFER_FULL";
    default:     return "UNKNOWN";
  }
}

void printAckStatus(const rdm_ack_t& ack, const char* pidName) {
  if (ack.type == RDM_RESPONSE_TYPE_NACK_REASON) {
    Serial.printf("    [NACK] %s → %s (0x%04X)\n",
                  pidName, nackReasonStr(ack.nack_reason), (uint16_t)ack.nack_reason);
  } else if (ack.type == RDM_RESPONSE_TYPE_ACK_TIMER) {
    Serial.printf("    [ACK_TIMER] %s → wait %u ticks\n", pidName, (unsigned)ack.timer);
  }
}

void rdmQueryDevice(dmx_port_t port, const rdm_uid_t* uid, RdmDevice& dev) {
  rdm_sub_device_t sub = RDM_SUB_DEVICE_ROOT;
  rdm_ack_t ack;

  // ── DeviceInfo ──────────────────────────────────────────────
  rdm_device_info_t info;
  memset(&info, 0, sizeof(info));
  if (rdm_send_get_device_info(port, uid, sub, &info, &ack) > 0) {
    dev.footprint      = info.footprint;
    dev.subDeviceCount = info.sub_device_count;
    Serial.printf("    Footprint: %d ch | Sub-devices: %d\n",
                  dev.footprint, dev.subDeviceCount);
  } else {
    printAckStatus(ack, "GET_DEVICE_INFO");
  }

  // ── DMX start address ───────────────────────────────────────
  if (rdm_send_get_dmx_start_address(port, uid, sub, &dev.dmxAddress, &ack) > 0) {
    Serial.printf("    DMX start: %d\n", dev.dmxAddress);
  } else {
    printAckStatus(ack, "GET_DMX_START_ADDRESS");
    dev.dmxAddress = 0;
  }

  // ── Software version label ──────────────────────────────────
  memset(dev.swVersion, 0, sizeof(dev.swVersion));
  if (rdm_send_get_software_version_label(port, uid, sub,
                                          dev.swVersion,
                                          sizeof(dev.swVersion) - 1, &ack) > 0) {
    Serial.printf("    SW: \"%s\"\n", dev.swVersion);
  } else {
    printAckStatus(ack, "GET_SOFTWARE_VERSION_LABEL");
    strncpy(dev.swVersion, "(unknown)", sizeof(dev.swVersion) - 1);
  }

  // ── Identify status ──────────────────────────────────────────
  bool identifying = false;
  if (rdm_send_get_identify_device(port, uid, sub, &identifying, &ack) > 0) {
    Serial.printf("    Identify: %s\n", identifying ? "YES" : "No");
  } else {
    printAckStatus(ack, "GET_IDENTIFY_DEVICE");
  }
}

bool rdmSetDmxAddress(dmx_port_t port, const rdm_uid_t* uid, uint16_t address) {
  rdm_ack_t ack;
  bool ok = rdm_send_set_dmx_start_address(port, uid, RDM_SUB_DEVICE_ROOT, address, &ack);
  if (!ok) printAckStatus(ack, "SET_DMX_START_ADDRESS");
  return ok;
}

bool rdmSetIdentify(dmx_port_t port, const rdm_uid_t* uid, bool enable) {
  rdm_ack_t ack;
  bool ok = rdm_send_set_identify_device(port, uid, RDM_SUB_DEVICE_ROOT,
                                         (uint8_t)enable, &ack);
  if (!ok) printAckStatus(ack, "SET_IDENTIFY_DEVICE");
  return ok;
}

void rdmDiscoverPort(dmx_port_t port, RdmDevice* devices,
                     int& count, const char* portName) {
  Serial.printf("\n[RDM] Discovery on %s...\n", portName);

  rdm_uid_t foundUids[RDM_MAX_DEVICES];
  int found = (int)rdm_discover_devices_simple(port, foundUids, RDM_MAX_DEVICES);
  Serial.printf("[RDM] %s: %d device(s)\n", portName, found);

  for (int i = 0; i < count; i++) devices[i].active = false;

  for (int i = 0; i < found; i++) {
    bool isNew = true;
    for (int j = 0; j < count; j++) {
      if (memcmp(&devices[j].uid, &foundUids[i], sizeof(rdm_uid_t)) == 0) {
        devices[j].active = true;
        isNew = false;
        // Re-read DMX address in case it changed
        rdm_ack_t ack;
        uint16_t newAddr = 0;
        if (rdm_send_get_dmx_start_address(port, &foundUids[i],
                                           RDM_SUB_DEVICE_ROOT, &newAddr, &ack) > 0) {
          if (newAddr != devices[j].dmxAddress) {
            Serial.printf("[RDM] %s Dev%d: addr %d→%d\n",
                          portName, j, devices[j].dmxAddress, newAddr);
            devices[j].dmxAddress = newAddr;
          }
        }
        break;
      }
    }
    if (isNew && count < RDM_MAX_DEVICES) {
      Serial.printf("[RDM] %s New: UID " UIDSTR "\n", portName, UID2STR(foundUids[i]));
      RdmDevice& dev = devices[count];
      memset(&dev, 0, sizeof(RdmDevice));
      dev.uid    = foundUids[i];
      dev.active = true;
      rdmQueryDevice(port, &foundUids[i], dev);
      count++;
    }
  }

  for (int i = 0; i < count; i++) {
    if (!devices[i].active) {
      Serial.printf("[RDM] %s UID " UIDSTR " lost!\n", portName, UID2STR(devices[i].uid));
    }
  }
}

// ═══════════════════════════════════════════════════════════════
//  ARTNET CALLBACK – only copy data, never call dmx_send() here
// ═══════════════════════════════════════════════════════════════

void onArtNetFrame(uint16_t universe, uint16_t numberOfChannels,
                   uint8_t sequence, uint8_t* dmxData) {
  uint16_t idx = universe - (uint16_t)startUniverse;
  if (idx >= (uint16_t)maxUniverses) return;
  lastArtnetFrame = millis();
  uint16_t channels = min((uint16_t)(DMX_PACKET_SIZE - 1), numberOfChannels);
  if (universe == (uint16_t)startUniverse) {
    memcpy((void*)&dataA[1], dmxData, channels);
    dmxUpdateA = true;
    artnetFramesA++;
  } else {
    memcpy((void*)&dataB[1], dmxData, channels);
    dmxUpdateB = true;
    artnetFramesB++;
  }
}

// ═══════════════════════════════════════════════════════════════
//  SETUP
// ═══════════════════════════════════════════════════════════════

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== ESP32 ArtNet→DMX (Runtime WiFi Config) ===");

#if RESET_WIFI_PIN >= 0
  pinMode(RESET_WIFI_PIN, INPUT_PULLUP);
#endif

  memset((void*)dataA, 0, DMX_PACKET_SIZE);
  memset((void*)dataB, 0, DMX_PACKET_SIZE);

  // Build unique device name from last 3 bytes of MAC
  uint8_t mac[6];
  WiFi.macAddress(mac);
  snprintf(dynamicName, sizeof(dynamicName),
           "ESP-ArtNet-%02X%02X%02X", mac[3], mac[4], mac[5]);
  Serial.println("Device name: " + String(dynamicName));

  // ── Determine WiFi mode ──────────────────────────────────────
  uint8_t storedMode = loadWifiMode();
  wifiMode = storedMode;
  bool forcePortal   = (storedMode == 255);  // 255 = never configured

  // BOOT button long-press (> 3 s) → force captive portal
#if RESET_WIFI_PIN >= 0
  if (!forcePortal && digitalRead(RESET_WIFI_PIN) == LOW) {
    Serial.println("[Button] BOOT held – checking long-press...");
    unsigned long held = millis();
    while (digitalRead(RESET_WIFI_PIN) == LOW) {
      if (millis() - held > 3000) {
        Serial.println("[Button] Long-press → resetting WiFi config.");
        clearWifiConfig();
        forcePortal = true;
        break;
      }
      delay(50);
    }
  }
#endif

  if (forcePortal || storedMode == MODE_CAPTIVE) {
    runCaptivePortal();  // never returns – ESP.restart() inside
    return;
  }

  // ── MODE_STA ─────────────────────────────────────────────────
  if (storedMode == MODE_STA) {
    String ssid = loadStaSsid();
    String pw   = loadStaPassword();
    if (ssid.length() == 0) {
      runCaptivePortal();
      return;
    }
    if (!connectWiFi(ssid, pw)) {
      if (!loadStaVerified()) {
        // network never reached since the setup: probably a typing error, settings can be entered again
        Serial.println("[WiFi] Credentials failed – launching portal.");
        clearWifiConfig();
        runCaptivePortal();
        return;
      }
      // known network not reachable (router off, power cut): keep the settings, try again
      Serial.println("[WiFi] Network not reachable – settings kept, restarting in 30 s");
      delay(30000);
      ESP.restart();
    }
    if (!loadStaVerified()) saveStaVerified(true);
  }

  // ── MODE_AP ──────────────────────────────────────────────────
  if (storedMode == MODE_AP) {
    WiFi.mode(WIFI_AP);
    WiFi.softAPConfig(AP_IP, AP_IP, AP_SUBNET);
    String devpw = loadDevicePassword();
    if (devpw.length()) {
      WiFi.softAP(dynamicName, devpw.c_str());   // WPA2 with the device password
    } else {
      WiFi.softAP(dynamicName);                  // older setup without password: open, set one in the portal
      Serial.println("[AP] WARNING: open access point, set a device password (portal or \"set-password\")");
    }
    Serial.println("[AP] SSID: " + String(dynamicName));
    Serial.println("[AP] IP:   " + WiFi.softAPIP().toString());
  }

  // ── mDNS (STA only) ──────────────────────────────────────────
  if (storedMode == MODE_STA) {
    if (MDNS.begin(dynamicName)) {
      Serial.println("[mDNS] " + String(dynamicName) + ".local");
    }
  }

  // ── OTA (STA only) ───────────────────────────────────────────
  if (storedMode == MODE_STA) {
    setupOTA();
  }

  // ── ArtNet ───────────────────────────────────────────────────
  artnet.setArtDmxCallback(onArtNetFrame);
  artnet.begin(dynamicName);

  // ── Status page ──────────────────────────────────────────────
  startStatusServer();

  // ── DMX driver (esp_dmx 4.1.0) ───────────────────────────────
  dmx_config_t config = DMX_CONFIG_DEFAULT;
  dmx_personality_t personalities[] = { {512, "Full Universe"} };
  const int personality_count = 1;

  dmx_driver_install(dmxPortA, &config, personalities, personality_count);
  dmx_driver_install(dmxPortB, &config, personalities, personality_count);

  dmx_set_pin(dmxPortA, transmitPinA, receivePinA, enablePinA);
  dmx_set_pin(dmxPortB, transmitPinB, receivePinB, enablePinB);

  Serial.println("[DMX] Driver installed.");

  // ── Initial RDM discovery ─────────────────────────────────────
  rdmDiscoverPort(dmxPortA, rdmDevicesA, rdmCountA, "Port A");
  rdmDiscoverPort(dmxPortB, rdmDevicesB, rdmCountB, "Port B");
  lastRdmDiscovery = millis();
  rdmInitDone = true;

  Serial.println("\n=== System ready ===");
  Serial.println("Tip: Send \"reset-wifi\" via Serial to re-open the config portal.");
  Serial.println("RDM discovery runs every 15 s while no ArtNet arrives, \"rdm-discover\" runs it now.");
}

// ═══════════════════════════════════════════════════════════════
//  LOOP
// ═══════════════════════════════════════════════════════════════

void loop() {

  // ── Serial commands ──────────────────────────────────────────
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd == "reset-wifi") {
      Serial.println("[Serial] Resetting WiFi config – rebooting into portal...");
      clearWifiConfig();
      delay(500);
      ESP.restart();
    } else if (cmd.startsWith("set-password ")) {
      String npw = cmd.substring(13);
      if (npw.length() >= 8 && npw.length() <= 63) {
        saveDevicePassword(npw);
        Serial.println("[Serial] Device password saved, active after reboot.");
      } else {
        Serial.println("[Serial] Device password: 8 to 63 characters.");
      }
    } else if (cmd == "rdm-list") {
      printRdmDeviceList();
    } else if (cmd == "rdm-discover") {
      rdmDiscoverNow = true;
    }
  }

  // ── BOOT button held for 3 s while running → setup portal ───
  // (before only checked in the first second after a reset, hard to hit: holding BOOT
  // during the reset itself starts the ESP32 download mode instead of the sketch)
#if RESET_WIFI_PIN >= 0
  {
    static unsigned long bootPressed = 0;
    if (digitalRead(RESET_WIFI_PIN) == LOW) {
      if (!bootPressed) bootPressed = millis() | 1;
      else if (millis() - bootPressed > 3000) {
        Serial.println("[Button] BOOT held 3 s – resetting WiFi config, rebooting into portal...");
        clearWifiConfig();
        delay(500);
        ESP.restart();
      }
    } else {
      bootPressed = 0;
    }
  }
#endif

  uint8_t storedMode = wifiMode;

  // ── WiFi reconnect (STA only) ────────────────────────────────
  if (storedMode == MODE_STA && WiFi.status() != WL_CONNECTED) {
    Serial.println("[WiFi] Lost – reconnecting...");
    WiFi.disconnect();
    delay(500);
    String ssid = loadStaSsid();
    String pw   = loadStaPassword();
    if (connectWiFi(ssid, pw, 10000)) {
      MDNS.end();
      if (MDNS.begin(dynamicName)) {
        Serial.println("[mDNS] Restarted.");
      }
    } else {
      Serial.println("[WiFi] Reconnect failed – restarting in 5 s");
      delay(5000);
      ESP.restart();
    }
    return;
  }

  // ── OTA handler (STA only) ───────────────────────────────────
  if (storedMode == MODE_STA) {
    ArduinoOTA.handle();
  }

  // ── ArtNet ───────────────────────────────────────────────────
  artnet.read();
  portalServer.handleClient();   // status page

  // ── DMX send ─────────────────────────────────────────────────
  if (dmxUpdateA) {
    dmxUpdateA = false;
    dmx_write(dmxPortA, (const void*)dataA, DMX_PACKET_SIZE);
    dmx_send(dmxPortA);
  }
  if (dmxUpdateB) {
    dmxUpdateB = false;
    dmx_write(dmxPortB, (const void*)dataB, DMX_PACKET_SIZE);
    dmx_send(dmxPortB);
  }

  // ── Periodic RDM discovery (only while no ArtNet show runs) ──
  bool artnetIdle = (lastArtnetFrame == 0 || millis() - lastArtnetFrame > RDM_DISCOVERY_IDLE);
  if (rdmInitDone && (rdmDiscoverNow ||
                      (artnetIdle && millis() - lastRdmDiscovery > RDM_DISCOVERY_INTERVAL))) {
    rdmDiscoverNow = false;
    lastRdmDiscovery = millis();
    rdmDiscoverPort(dmxPortA, rdmDevicesA, rdmCountA, "Port A");
    rdmDiscoverPort(dmxPortB, rdmDevicesB, rdmCountB, "Port B");
  }
}

// ═══════════════════════════════════════════════════════════════
//  PUBLIC HELPER FUNCTIONS
// ═══════════════════════════════════════════════════════════════

bool setDeviceAddressA(int idx, uint16_t addr) {
  if (idx < 0 || idx >= rdmCountA || !rdmDevicesA[idx].active) return false;
  bool ok = rdmSetDmxAddress(dmxPortA, &rdmDevicesA[idx].uid, addr);
  if (ok) rdmDevicesA[idx].dmxAddress = addr;
  return ok;
}

bool setDeviceAddressB(int idx, uint16_t addr) {
  if (idx < 0 || idx >= rdmCountB || !rdmDevicesB[idx].active) return false;
  bool ok = rdmSetDmxAddress(dmxPortB, &rdmDevicesB[idx].uid, addr);
  if (ok) rdmDevicesB[idx].dmxAddress = addr;
  return ok;
}

bool identifyDeviceA(int idx, bool enable) {
  if (idx < 0 || idx >= rdmCountA || !rdmDevicesA[idx].active) return false;
  return rdmSetIdentify(dmxPortA, &rdmDevicesA[idx].uid, enable);
}

bool identifyDeviceB(int idx, bool enable) {
  if (idx < 0 || idx >= rdmCountB || !rdmDevicesB[idx].active) return false;
  return rdmSetIdentify(dmxPortB, &rdmDevicesB[idx].uid, enable);
}

void printRdmDeviceList() {
  Serial.println("\n── RDM Device List ──────────────────────────");
  Serial.printf("Port A: %d device(s)\n", rdmCountA);
  for (int i = 0; i < rdmCountA; i++) {
    Serial.printf("  [%d] UID:" UIDSTR " | Addr:%d | SW:%s | %s\n",
                  i, UID2STR(rdmDevicesA[i].uid),
                  rdmDevicesA[i].dmxAddress,
                  rdmDevicesA[i].swVersion,
                  rdmDevicesA[i].active ? "ACTIVE" : "OFFLINE");
  }
  Serial.printf("Port B: %d device(s)\n", rdmCountB);
  for (int i = 0; i < rdmCountB; i++) {
    Serial.printf("  [%d] UID:" UIDSTR " | Addr:%d | SW:%s | %s\n",
                  i, UID2STR(rdmDevicesB[i].uid),
                  rdmDevicesB[i].dmxAddress,
                  rdmDevicesB[i].swVersion,
                  rdmDevicesB[i].active ? "ACTIVE" : "OFFLINE");
  }
  Serial.println("─────────────────────────────────────────────");
}
