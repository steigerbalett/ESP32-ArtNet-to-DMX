// Web pages of the setup portal, the "saved" page and the status page.
// Kept out of the .ino: the Arduino prototype generator (ctags) can misread
// JavaScript in raw strings there and insert prototypes into the string.
#pragma once
#include <Arduino.h>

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
