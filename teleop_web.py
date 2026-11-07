# -*- coding: utf-8 -*-
"""
원격 조종 웹 화면 (teleop.py 와 bt_remote.py 가 같이 사용).

make_handler(link) 의 link 는 다음 메서드가 있어야 합니다.
  command(speed, steer, override)  브라우저 명령 전달
  status() -> dict                 화면에 표시할 상태
  jpeg() -> (frame_id, bytes)      최신 카메라 JPEG
있으면 쓰는 메서드 (없으면 화면에서 센서 스위치·LiDAR 그림이 숨겨짐)
  set_sensors({'camera'|'ultrasonic'|'lidar': bool})   센서 켜기/끄기
  lidar_view() -> dict                                  LiDAR 점·섹터 거리

경로
  /            조종 화면
  /cmd         ?speed=&steer=&override=   -> 상태 JSON
  /sensors     ?camera=0|1&ultrasonic=0|1&lidar=0|1 -> 상태 JSON
  /lidar       LiDAR 점 JSON
  /stream      카메라 MJPEG

표준 라이브러리만 사용합니다 (OpenCV 불필요).
"""
import json
import socketserver
import sys
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from urllib.parse import parse_qs, urlparse


class Server(socketserver.ThreadingMixIn, HTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def handle_error(self, request, client_address):
        # 브라우저가 먼저 끊은 경우(Wi-Fi 끊김·창 닫기)는 정상이므로 로그를 남기지 않음
        if isinstance(sys.exc_info()[1], (BrokenPipeError, ConnectionResetError, ConnectionAbortedError)):
            return
        HTTPServer.handle_error(self, request, client_address)


def make_handler(link):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _send(self, body, ctype):
            self.send_response(200)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def _json(self, obj):
            self._send(json.dumps(obj).encode('utf-8'), 'application/json')

        def do_GET(self):
            try:
                self._route()
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass                    # 브라우저가 응답 전에 끊음 (Wi-Fi 끊김·창 닫기)

        def _route(self):
            url = urlparse(self.path)
            q = parse_qs(url.query)
            if url.path == '/':
                self._send(PAGE.encode('utf-8'), 'text/html; charset=utf-8')
            elif url.path == '/cmd':
                try:
                    link.command(float(q.get('speed', ['0'])[0]),
                                 float(q.get('steer', ['0'])[0]),
                                 q.get('override', ['0'])[0] == '1')
                except ValueError:
                    self.send_error(400)
                    return
                self._json(link.status())
            elif url.path == '/sensors':
                if not hasattr(link, 'set_sensors'):
                    self.send_error(404)
                    return
                link.set_sensors(dict((k, q[k][0] == '1')
                                      for k in ('camera', 'ultrasonic', 'lidar') if k in q))
                self._json(link.status())
            elif url.path == '/lidar':
                if not hasattr(link, 'lidar_view'):
                    self.send_error(404)
                    return
                self._json(link.lidar_view())
            elif url.path == '/stream':
                self._stream()
            else:
                self.send_error(404)

        def _stream(self):
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            last = -1
            try:
                while True:
                    fid, jpg = link.jpeg()
                    if jpg is None or fid == last:
                        time.sleep(0.02)
                        continue
                    last = fid
                    self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\n')
                    self.wfile.write(('Content-Length: %d\r\n\r\n' % len(jpg)).encode('ascii'))
                    self.wfile.write(jpg)
                    self.wfile.write(b'\r\n')
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass

    return Handler


PAGE = r"""<!doctype html>
<html lang="ko"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, user-scalable=no">
<title>AutoCar 원격 조종</title>
<style>
  :root { --bg:#14161a; --panel:#1f2329; --line:#30353d; --text:#e8eaed; --dim:#9aa0a6;
          --accent:#4c8bf5; --warn:#f2a33a; --stop:#e5484d; --ok:#3fb950; --off:#4a4f57; }
  * { box-sizing:border-box; }
  body { margin:0; background:var(--bg); color:var(--text);
         font:15px/1.4 system-ui, -apple-system, "Malgun Gothic", sans-serif; }
  main { max-width:1100px; margin:0 auto; padding:16px; display:grid; gap:16px;
         grid-template-columns: minmax(0,1fr) 300px; align-items:start; }
  @media (max-width: 800px) { main { grid-template-columns: 1fr; } }
  .col { display:grid; gap:16px; min-width:0; }
  .card { background:var(--panel); border:1px solid var(--line); border-radius:10px; padding:12px; min-width:0; }
  .card h2 { font-size:15px; margin:0; }
  .head { display:flex; align-items:center; gap:10px; margin-bottom:10px; }
  .head .info { margin-left:auto; color:var(--dim); font-size:12px; font-variant-numeric:tabular-nums; }
  .sensors { display:grid; grid-template-columns:1fr 1fr; gap:16px; }
  @media (max-width: 560px) { .sensors { grid-template-columns:1fr; } }

  .cam { position:relative; background:#000; border-radius:8px; overflow:hidden; aspect-ratio:1/1;
         width:min(100%, 52vh); margin:0 auto; }
  .cam img { width:100%; height:100%; object-fit:contain; display:block; }
  .badge { position:absolute; top:10px; left:10px; padding:4px 10px; border-radius:99px;
           font-weight:600; font-size:13px; background:rgba(0,0,0,.6); }
  .alert { position:absolute; bottom:10px; left:50%; transform:translateX(-50%); padding:6px 14px;
           border-radius:8px; background:var(--stop); font-weight:600; display:none; white-space:nowrap; }
  .offmask { position:absolute; inset:0; display:none; align-items:center; justify-content:center;
             background:rgba(20,22,26,.85); color:var(--dim); font-weight:600; }

  .switch { position:relative; width:42px; height:24px; flex:none; }
  .switch input { opacity:0; width:0; height:0; }
  .switch span { position:absolute; inset:0; border-radius:99px; background:var(--off); transition:.15s; cursor:pointer; }
  .switch span::after { content:""; position:absolute; top:3px; left:3px; width:18px; height:18px;
                        border-radius:50%; background:#fff; transition:.15s; }
  .switch input:checked + span { background:var(--ok); }
  .switch input:checked + span::after { transform:translateX(18px); }
  .switch input:disabled + span { opacity:.4; cursor:not-allowed; }
  .switch input:focus-visible + span { outline:2px solid var(--accent); outline-offset:2px; }

  .meter { margin:8px 0 14px; }
  .meter .row b { font-size:22px; font-variant-numeric:tabular-nums; }
  .track { height:10px; background:var(--bg); border-radius:5px; margin-top:6px; position:relative; overflow:hidden; }
  .track i { position:absolute; left:0; top:0; bottom:0; width:0; border-radius:5px; background:var(--ok); transition:width .1s; }
  .track u { position:absolute; top:0; bottom:0; width:2px; background:var(--stop); opacity:.8; }
  .muted { color:var(--dim); font-size:12px; }
  canvas { width:100%; aspect-ratio:1/1; display:block; background:var(--bg); border-radius:8px; cursor:pointer; }
  .sect { display:grid; grid-template-columns:repeat(3,1fr); gap:6px; margin-top:8px; text-align:center; }
  .sect div { background:var(--bg); border-radius:6px; padding:4px; }
  .sect b { display:block; font-variant-numeric:tabular-nums; }
  .sect span { color:var(--dim); font-size:11px; }
  .warn { display:none; margin-top:10px; padding:8px 10px; border-radius:8px; background:rgba(242,163,58,.15);
          border:1px solid var(--warn); color:var(--warn); font-size:13px; }

  h1 { font-size:17px; margin:0 0 10px; }
  .grid { display:grid; grid-template-columns:repeat(3,1fr); gap:8px; }
  .stat { background:var(--bg); border-radius:8px; padding:8px; text-align:center; }
  .stat b { display:block; font-size:20px; font-variant-numeric:tabular-nums; }
  .stat span { color:var(--dim); font-size:12px; }
  .pad { display:grid; grid-template-columns:repeat(3,1fr); gap:8px; margin-top:12px; }
  .pad button { height:64px; font-size:22px; border:1px solid var(--line); border-radius:10px;
                background:var(--bg); color:var(--text); touch-action:none; user-select:none; }
  .pad button.on { background:var(--accent); border-color:var(--accent); }
  .pad .stopbtn { background:var(--stop); border-color:var(--stop); font-size:15px; font-weight:700; }
  label { display:block; margin-top:12px; color:var(--dim); font-size:13px; }
  input[type=range] { width:100%; }
  .row { display:flex; justify-content:space-between; align-items:center; gap:8px; }
  .keys { color:var(--dim); font-size:12px; margin-top:12px; line-height:1.6; }
  kbd { background:var(--bg); border:1px solid var(--line); border-radius:4px; padding:0 5px; }
  .bar { height:8px; background:var(--bg); border-radius:4px; margin-top:10px; position:relative; }
  .bar i { position:absolute; top:0; bottom:0; left:50%; width:3px; background:var(--accent); border-radius:2px; }
</style></head>
<body><main>
  <div class="col">
    <section class="card">
      <div class="head">
        <h2>카메라</h2>
        <label class="switch sensor-ui" title="카메라 켜기/끄기"><input type="checkbox" data-sensor="camera" checked><span></span></label>
        <div class="info" id="camInfo"></div>
      </div>
      <div class="cam">
        <img id="cam" src="/stream" alt="AutoCar 카메라">
        <div class="offmask" id="camOff">카메라 꺼짐</div>
        <div class="badge" id="conn">연결 중…</div>
        <div class="alert" id="alert"></div>
      </div>
    </section>

    <div class="sensors sensor-ui">
      <section class="card">
        <div class="head">
          <h2>초음파</h2>
          <label class="switch" title="초음파 켜기/끄기"><input type="checkbox" data-sensor="ultrasonic" checked><span></span></label>
          <div class="info" id="usInfo"></div>
        </div>
        <div class="meter"><div class="row"><span class="muted">전방</span><b id="usF">-</b></div>
          <div class="track"><i id="usFbar"></i><u id="usFstop"></u></div></div>
        <div class="meter"><div class="row"><span class="muted">후방</span><b id="usR">-</b></div>
          <div class="track"><i id="usRbar"></i><u id="usRstop"></u></div></div>
        <div class="muted" id="usNote"></div>
      </section>

      <section class="card">
        <div class="head">
          <h2>LiDAR</h2>
          <label class="switch" title="LiDAR 켜기/끄기"><input type="checkbox" data-sensor="lidar"><span></span></label>
          <div class="info" id="ldInfo"></div>
        </div>
        <canvas id="radar" width="300" height="300" title="눌러서 표시 범위 변경"></canvas>
        <div class="sect">
          <div><b id="ldL">-</b><span>좌 cm</span></div>
          <div><b id="ldF">-</b><span>전방 cm</span></div>
          <div><b id="ldR">-</b><span>우 cm</span></div>
        </div>
      </section>
    </div>
    <div class="warn" id="guardWarn"></div>
  </div>

  <section class="card">
    <h1>AutoCar 원격 조종</h1>
    <div class="grid">
      <div class="stat"><b id="spd">0</b><span>속도</span></div>
      <div class="stat"><b id="front">-</b><span>전방 cm</span></div>
      <div class="stat"><b id="bat">-</b><span>배터리 V</span></div>
    </div>
    <div class="bar"><i id="steerbar"></i></div>
    <div class="pad">
      <span></span><button data-k="up">▲</button><span></span>
      <button data-k="left">◀</button><button class="stopbtn" data-k="stop">정지</button><button data-k="right">▶</button>
      <span></span><button data-k="down">▼</button><span></span>
    </div>
    <label><span class="row"><span>최대 속도</span><b id="speedv"></b></span>
      <input type="range" id="speed" min="25" max="99" value="40"></label>
    <label><span class="row"><span>조향 크기</span><b id="steerv"></b></span>
      <input type="range" id="steer" min="20" max="100" value="80"></label>
    <label class="row"><span>장애물 정지 끄기 (주의)</span><input type="checkbox" id="override"></label>
    <div class="keys"><kbd>↑</kbd><kbd>W</kbd> 전진 · <kbd>↓</kbd><kbd>S</kbd> 후진 ·
      <kbd>←</kbd><kbd>A</kbd> / <kbd>→</kbd><kbd>D</kbd> 조향 · <kbd>Space</kbd> 정지<br>
      창을 벗어나거나 연결이 끊기면 차가 자동으로 멈춥니다.</div>
  </section>
</main>
<script>
const held = new Set();
const keymap = {ArrowUp:'up', KeyW:'up', ArrowDown:'down', KeyS:'down',
                ArrowLeft:'left', KeyA:'left', ArrowRight:'right', KeyD:'right', Space:'stop'};
const $ = id => document.getElementById(id);
let steer = 0, stopUntil = 0, inflight = false, last = null;

// ------------------------------------------------------------------ 운전
function press(k, on) {
  if (k === 'stop') { if (on) { held.clear(); stopUntil = Date.now() + 500; } }
  else if (on) held.add(k); else held.delete(k);
  document.querySelectorAll('.pad button[data-k]').forEach(b => b.classList.toggle('on', held.has(b.dataset.k)));
}
addEventListener('keydown', e => {
  if (e.target.matches && e.target.matches('input[type=checkbox]') && e.code === 'Space') return;
  const k = keymap[e.code]; if (k) { press(k, true); e.preventDefault(); }
});
addEventListener('keyup', e => { const k = keymap[e.code]; if (k) { press(k, false); e.preventDefault(); } });
addEventListener('blur', () => press('stop', true));
document.addEventListener('visibilitychange', () => { if (document.hidden) press('stop', true); });
document.querySelectorAll('.pad button[data-k]').forEach(b => {
  const k = b.dataset.k;
  b.addEventListener('pointerdown', e => { b.setPointerCapture(e.pointerId); press(k, true); });
  ['pointerup', 'pointercancel', 'lostpointercapture'].forEach(t => b.addEventListener(t, () => press(k, false)));
});
const showSliders = () => { $('speedv').textContent = $('speed').value; $('steerv').textContent = $('steer').value + '%'; };
$('speed').oninput = showSliders; $('steer').oninput = showSliders; showSliders();

function tick() {
  const maxSpd = +$('speed').value, maxSteer = $('steer').value / 100;
  const stopping = Date.now() < stopUntil;
  const fwd = !stopping && held.has('up'), back = !stopping && held.has('down');
  const target = (held.has('right') ? 1 : 0) - (held.has('left') ? 1 : 0);
  steer += Math.max(-0.25, Math.min(0.25, target * maxSteer - steer));   // 부드럽게 꺾기
  const speed = fwd === back ? 0 : (fwd ? maxSpd : -maxSpd);
  $('steerbar').style.left = (50 + steer * 48) + '%';
  if (inflight) return;
  inflight = true;
  fetch(`/cmd?speed=${speed}&steer=${steer.toFixed(2)}&override=${$('override').checked ? 1 : 0}`, {cache: 'no-store'})
    .then(r => r.json()).then(show).catch(() => offline())
    .finally(() => { inflight = false; });
}

// ------------------------------------------------------------------ 센서 스위치
const switchHold = {};          // 방금 누른 스위치는 서버 응답이 올 때까지 화면 값을 유지
document.querySelectorAll('input[data-sensor]').forEach(sw => {
  sw.addEventListener('change', () => {
    const k = sw.dataset.sensor;
    switchHold[k] = Date.now() + 1500;
    fetch(`/sensors?${k}=${sw.checked ? 1 : 0}`, {cache: 'no-store'})
      .then(r => r.json()).then(s => { switchHold[k] = 0; show(s); })
      .catch(() => { switchHold[k] = 0; });
  });
});

// ------------------------------------------------------------------ 상태 표시
const fmt = v => v == null ? '-' : v;
function meter(bar, stopMark, v, lim, stopAt) {
  const max = lim.max || 200;
  bar.style.width = v == null ? '0' : Math.min(100, v / max * 100) + '%';
  bar.style.background = v == null ? 'var(--off)' : v < stopAt ? 'var(--stop)' : v < lim.slow ? 'var(--warn)' : 'var(--ok)';
  stopMark.style.left = Math.min(100, stopAt / max * 100) + '%';
}
function show(s) {
  last = s;
  if (s.link_down) offline();
  else {
    $('conn').textContent = s.rtt_ms == null ? '연결됨' : `블루투스 ${s.rtt_ms}ms`;
    $('conn').style.color = 'var(--ok)';
  }
  $('spd').textContent = s.speed;
  $('front').textContent = fmt(s.front);
  $('bat').textContent = s.battery == null ? '-' : s.battery.toFixed(1);
  $('alert').textContent = s.blocked ? s.blocked + ' — 정지' : '';
  $('alert').style.display = s.blocked ? 'block' : 'none';
  if (s.max_speed && $('speed').max != s.max_speed) { $('speed').max = s.max_speed; showSliders(); }

  const hasSensors = !!s.sensors;          // 블루투스 연결(bt_remote)에는 센서 스위치가 없음
  document.querySelectorAll('.sensor-ui').forEach(e => e.style.display = hasSensors ? '' : 'none');
  if (!hasSensors) { $('camOff').style.display = 'none'; $('guardWarn').style.display = 'none'; return; }

  const now = Date.now();
  document.querySelectorAll('input[data-sensor]').forEach(sw => {
    const k = sw.dataset.sensor;
    if (!(switchHold[k] > now)) sw.checked = !!s.sensors[k];
  });
  const ldSwitch = document.querySelector('input[data-sensor=lidar]');
  ldSwitch.disabled = !s.lidar_available;

  // 카메라
  $('camOff').style.display = s.sensors.camera ? 'none' : 'flex';
  $('camInfo').textContent = s.camera ? `${s.camera.fps == null ? '-' : s.camera.fps} fps · ${s.camera.size || '-'}` : '꺼짐';

  // 초음파
  const lim = s.limits || {stop: 25, slow: 60, rear: 25, max: 200};
  const u = s.ultra;
  $('usF').textContent = u ? fmt(u.front) + ' cm' : '꺼짐';
  $('usR').textContent = u ? fmt(u.rear) + ' cm' : '꺼짐';
  meter($('usFbar'), $('usFstop'), u && u.front, lim, lim.stop);
  meter($('usRbar'), $('usRstop'), u && u.rear, lim, lim.rear);
  $('usInfo').textContent = u ? '' : '꺼짐';
  $('usNote').textContent = `빨간 선: 정지 거리 (전방 ${lim.stop} cm · 후방 ${lim.rear} cm)`;

  // LiDAR
  $('ldInfo').textContent = !s.lidar_available ? '연결 안 됨' : s.sensors.lidar ? (lidarInfo || '켜는 중…') : '꺼짐';
  if (!s.sensors.lidar) {
    lidarInfo = ''; lastScan = null;
    ['ldL', 'ldF', 'ldR'].forEach(id => $(id).textContent = '-');
    drawRadar(null, s.lidar_available ? 'LiDAR 꺼짐' : 'LiDAR 연결 안 됨');
  }

  // 장애물 정지에 쓰는 센서가 꺼져 있으면 경고
  const g = s.guard || {front: true, rear: true};
  const w = [];
  if (!g.front) w.push('전방 장애물 감지 꺼짐 (초음파·LiDAR 모두 꺼짐)');
  if (!g.rear) w.push('후방 장애물 감지 꺼짐 (초음파 꺼짐)');
  $('guardWarn').textContent = w.length ? '⚠ ' + w.join(' · ') + ' — 충돌에 주의하세요' : '';
  $('guardWarn').style.display = w.length ? 'block' : 'none';
}
function offline() { $('conn').textContent = '연결 끊김'; $('conn').style.color = 'var(--stop)'; }

// ------------------------------------------------------------------ LiDAR 레이더
const ranges = [100, 200, 400, 800];      // cm, 캔버스를 누르면 바뀜
let rangeIdx = 1, lidarInflight = false, lidarInfo = '', lastScan = null;
$('radar').addEventListener('click', () => { rangeIdx = (rangeIdx + 1) % ranges.length; drawRadar(lastScan); });

function drawRadar(v, message) {
  const cv = $('radar'), dpr = window.devicePixelRatio || 1;
  const size = Math.round(cv.clientWidth * dpr) || 300;
  if (cv.width !== size) { cv.width = size; cv.height = size; }
  const ctx = cv.getContext('2d'), css = getComputedStyle(document.documentElement);
  const c = n => css.getPropertyValue(n).trim();
  const R = ranges[rangeIdx], mid = size / 2, k = (size / 2 - 6 * dpr) / R;
  ctx.clearRect(0, 0, size, size);
  ctx.lineWidth = dpr;
  ctx.font = `${11 * dpr}px system-ui, sans-serif`;
  // 거리 원
  for (let i = 1; i <= 4; i++) {
    const r = R * i / 4;
    ctx.strokeStyle = c('--line');
    ctx.beginPath(); ctx.arc(mid, mid, r * k, 0, Math.PI * 2); ctx.stroke();
    ctx.fillStyle = c('--dim');
    ctx.fillText(r >= 100 ? (r / 100) + 'm' : r + 'cm', mid + 3 * dpr, mid - r * k + 12 * dpr);
  }
  ctx.beginPath(); ctx.moveTo(mid, 0); ctx.lineTo(mid, size); ctx.moveTo(0, mid); ctx.lineTo(size, mid); ctx.stroke();
  // 차 (위쪽이 정면, LiDAR 가 원점)
  const off = (v && v.offset_cm) || 10;
  ctx.fillStyle = c('--accent');
  ctx.globalAlpha = 0.35;
  ctx.fillRect(mid - 10 * k, mid - off * k, 20 * k, 40 * k);
  ctx.globalAlpha = 1;
  ctx.beginPath(); ctx.arc(mid, mid, 3 * dpr, 0, Math.PI * 2); ctx.fill();
  if (message) {
    ctx.fillStyle = c('--dim'); ctx.textAlign = 'center';
    ctx.font = `600 ${14 * dpr}px system-ui, sans-serif`;
    ctx.fillText(message, mid, mid - 30 * dpr); ctx.textAlign = 'start';
    return;
  }
  if (!v) return;
  const lim = (last && last.limits) || {stop: 25, slow: 60};
  for (const [a, cm] of v.points) {
    if (cm > R) continue;
    const t = a * Math.PI / 180;
    const x = mid + Math.sin(t) * cm * k, y = mid - Math.cos(t) * cm * k;
    const d = cm - off;
    ctx.fillStyle = d < lim.stop ? c('--stop') : d < lim.slow ? c('--warn') : c('--ok');
    ctx.fillRect(x - 1.5 * dpr, y - 1.5 * dpr, 3 * dpr, 3 * dpr);
  }
}
function pollLidar() {
  if (lidarInflight || !last || !last.sensors || !last.sensors.lidar || document.hidden) return;
  lidarInflight = true;
  fetch('/lidar', {cache: 'no-store'}).then(r => r.json()).then(v => {
    if (!v.on) return;
    lastScan = v;
    $('ldL').textContent = fmt(v.left); $('ldF').textContent = fmt(v.front); $('ldR').textContent = fmt(v.right);
    lidarInfo = `${v.hz == null ? '-' : v.hz} 회/초 · ${v.points.length}점 · 범위 ${ranges[rangeIdx] / 100}m`;
    $('ldInfo').textContent = lidarInfo;
    drawRadar(v);
  }).catch(() => {}).finally(() => { lidarInflight = false; });
}
drawRadar(null, 'LiDAR 꺼짐');
addEventListener('resize', () => drawRadar(lastScan));
setInterval(tick, 100);
setInterval(pollLidar, 250);
</script>
</body></html>
"""
