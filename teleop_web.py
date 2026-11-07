# -*- coding: utf-8 -*-
"""
원격 조종 웹 화면 (teleop.py 와 bt_remote.py 가 같이 사용).

make_handler(link) 의 link 는 다음 세 메서드만 있으면 됩니다.
  command(speed, steer, override)  브라우저 명령 전달
  status() -> dict                 화면에 표시할 상태
  jpeg() -> (frame_id, bytes)      최신 카메라 JPEG

표준 라이브러리만 사용합니다 (OpenCV 불필요).
"""
import json
import socketserver
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from urllib.parse import parse_qs, urlparse


class Server(socketserver.ThreadingMixIn, HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def make_handler(teleop):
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

        def do_GET(self):
            url = urlparse(self.path)
            if url.path == '/':
                self._send(PAGE.encode('utf-8'), 'text/html; charset=utf-8')
            elif url.path == '/cmd':
                q = parse_qs(url.query)
                try:
                    teleop.command(float(q.get('speed', ['0'])[0]),
                                   float(q.get('steer', ['0'])[0]),
                                   q.get('override', ['0'])[0] == '1')
                except ValueError:
                    self.send_error(400)
                    return
                self._send(json.dumps(teleop.status()).encode('utf-8'), 'application/json')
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
                    fid, jpg = teleop.jpeg()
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
          --accent:#4c8bf5; --warn:#f2a33a; --stop:#e5484d; --ok:#3fb950; }
  * { box-sizing:border-box; }
  body { margin:0; background:var(--bg); color:var(--text);
         font:15px/1.4 system-ui, -apple-system, "Malgun Gothic", sans-serif; }
  main { max-width:960px; margin:0 auto; padding:16px; display:grid; gap:16px;
         grid-template-columns: minmax(0,1fr) 300px; }
  @media (max-width: 760px) { main { grid-template-columns: 1fr; } }
  .cam { position:relative; background:#000; border-radius:10px; overflow:hidden; aspect-ratio:1/1; }
  .cam img { width:100%; height:100%; object-fit:contain; display:block; }
  .badge { position:absolute; top:10px; left:10px; padding:4px 10px; border-radius:99px;
           font-weight:600; font-size:13px; background:rgba(0,0,0,.6); }
  .alert { position:absolute; bottom:10px; left:50%; transform:translateX(-50%); padding:6px 14px;
           border-radius:8px; background:var(--stop); font-weight:600; display:none; }
  .panel { background:var(--panel); border:1px solid var(--line); border-radius:10px; padding:14px; }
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
  .row { display:flex; justify-content:space-between; align-items:center; }
  .keys { color:var(--dim); font-size:12px; margin-top:12px; line-height:1.6; }
  kbd { background:var(--bg); border:1px solid var(--line); border-radius:4px; padding:0 5px; }
  .bar { height:8px; background:var(--bg); border-radius:4px; margin-top:6px; position:relative; }
  .bar i { position:absolute; top:0; bottom:0; left:50%; width:3px; background:var(--accent); border-radius:2px; }
</style></head>
<body><main>
  <section>
    <div class="cam">
      <img id="cam" src="/stream" alt="AutoCar 카메라">
      <div class="badge" id="conn">연결 중…</div>
      <div class="alert" id="alert"></div>
    </div>
  </section>
  <section class="panel">
    <h1>AutoCar 원격 조종</h1>
    <div class="grid">
      <div class="stat"><b id="spd">0</b><span>속도</span></div>
      <div class="stat"><b id="front">-</b><span>전방 cm</span></div>
      <div class="stat"><b id="rear">-</b><span>후방 cm</span></div>
      <div class="stat"><b id="lidarL">-</b><span>LiDAR 좌</span></div>
      <div class="stat"><b id="lidarR">-</b><span>LiDAR 우</span></div>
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
let steer = 0, stopUntil = 0, inflight = false;

function press(k, on) {
  if (k === 'stop') { if (on) { held.clear(); stopUntil = Date.now() + 500; } }
  else if (on) held.add(k); else held.delete(k);
  document.querySelectorAll('.pad button[data-k]').forEach(b => b.classList.toggle('on', held.has(b.dataset.k)));
}
addEventListener('keydown', e => { const k = keymap[e.code]; if (k) { press(k, true); e.preventDefault(); } });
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
function show(s) {
  if (s.link_down) offline();
  else {
    $('conn').textContent = s.rtt_ms == null ? '연결됨' : `블루투스 ${s.rtt_ms}ms`;
    $('conn').style.color = 'var(--ok)';
  }
  $('spd').textContent = s.speed;
  $('front').textContent = s.front ?? '-'; $('rear').textContent = s.rear ?? '-';
  $('lidarL').textContent = s.lidar?.left ?? '-'; $('lidarR').textContent = s.lidar?.right ?? '-';
  $('bat').textContent = s.battery == null ? '-' : s.battery.toFixed(1);
  $('alert').textContent = s.blocked ? s.blocked + ' — 정지' : '';
  $('alert').style.display = s.blocked ? 'block' : 'none';
  if ($('speed').max != s.max_speed) { $('speed').max = s.max_speed; showSliders(); }
}
function offline() { $('conn').textContent = '연결 끊김'; $('conn').style.color = 'var(--stop)'; }
setInterval(tick, 100);
</script>
</body></html>
"""
