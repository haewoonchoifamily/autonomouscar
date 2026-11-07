# -*- coding: utf-8 -*-
"""
AutoCar III 원격 조종 (PC 브라우저에서 직접 운전).

AutoCar 에서 이 프로그램을 실행하면 작은 웹 서버가 열립니다.
PC 브라우저로 http://<AutoCar IP>:8080 에 접속하면 카메라 영상을 보면서
키보드(방향키/WASD) 나 화면 버튼으로 운전할 수 있습니다.

안전 장치
  - 데드맨: 브라우저 명령이 DEADMAN_SEC 동안 끊기면 (창 전환·네트워크 끊김) 자동 정지
  - 전방 초음파(+LiDAR)가 STOP_DIST 이내면 전진 차단, 후방이 REAR_MIN_DIST 이내면 후진 차단
    (화면의 '장애물 정지 끄기' 로 해제 가능)
  - 배터리가 BATTERY_LOW_V 이하이면 정지

실행 예
  AutoCar 에서     : python3 teleop.py            (브라우저: http://192.168.101.101:8080)
  LiDAR 도 사용     : python3 teleop.py --lidar
  PC 시뮬레이션    : python teleop.py --sim       (브라우저: http://127.0.0.1:8080)
                     ('localhost' 는 Windows 에서 IPv6 를 먼저 시도해 요청마다 2초씩 늦어짐)

표준 라이브러리만 사용하므로 추가 설치가 필요 없습니다 (Jetson Python 3.6 호환).
"""
import argparse
import json
import os
import socketserver
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from urllib.parse import parse_qs, urlparse

import cv2

from config import Config
from controller import clip
from obstacle import LidarMonitor

DEADMAN_SEC = 0.5           # 이 시간 동안 명령이 없으면 정지
CONTROL_HZ = 20
JPEG_QUALITY = 70


class Teleop(object):
    """하드웨어는 이 클래스의 제어 스레드에서만 다룹니다 (HTTP 스레드는 명령만 전달)."""

    def __init__(self, hw, cfg, max_speed):
        self.hw = hw
        self.cfg = cfg
        self.max_speed = max_speed
        self.lidar = None
        if cfg.USE_LIDAR and hw.has_lidar():
            self.lidar = LidarMonitor(hw, cfg)
            self.lidar.start()

        self._lock = threading.Lock()
        self._speed = 0             # 요청 속도 -max~max (음수=후진)
        self._steer = 0.0           # 요청 조향 -1(좌)~1(우)
        self._override = False      # True 면 장애물 정지 해제
        self._last_cmd = 0.0
        self._jpeg = None
        self._jpeg_id = 0
        self._status = {}
        self._running = True
        self._battery = None
        self._t_aux = 0.0
        self._thread = threading.Thread(target=self._loop)
        self._thread.daemon = True

    # ---------------------------------------------------------------- HTTP 스레드에서 호출
    def command(self, speed, steer, override):
        with self._lock:
            self._speed = int(clip(speed, -self.max_speed, self.max_speed))
            self._steer = clip(steer, -1.0, 1.0)
            self._override = override
            self._last_cmd = time.time()

    def jpeg(self):
        with self._lock:
            return self._jpeg_id, self._jpeg

    def status(self):
        with self._lock:
            return dict(self._status)

    # ---------------------------------------------------------------- 제어 스레드
    def start(self):
        self._thread.start()

    def stop(self):
        self._running = False
        self._thread.join(timeout=2.0)
        if self.lidar is not None:
            self.lidar.stop()
        self.hw.close()

    def _loop(self):
        period = 1.0 / CONTROL_HZ
        while self._running:
            t0 = time.time()
            try:
                self._step(t0)
            except Exception as e:
                print('[teleop] 제어 오류: %s' % e)
                self.hw.stop()
            time.sleep(max(0.0, period - (time.time() - t0)))
        self.hw.stop()

    def _step(self, now):
        cfg = self.cfg
        with self._lock:
            speed, steer, override = self._speed, self._steer, self._override
            alive = now - self._last_cmd < DEADMAN_SEC

        frame = self.hw.frame()
        front, rear = self.hw.ultrasonic()
        sectors = self.lidar.snapshot() if self.lidar is not None else None
        if sectors is not None and sectors.front is not None:
            front = sectors.front if front is None else min(front, sectors.front)

        if now - self._t_aux > cfg.AUX_SENSOR_PERIOD:
            self._t_aux = now
            self._battery = self.hw.battery()

        blocked = ''
        if not alive:
            speed = 0
        if self._battery is not None and self._battery < cfg.BATTERY_LOW_V:
            speed, blocked = 0, '배터리 부족'
        elif not override:
            if speed > 0 and front is not None and front < cfg.STOP_DIST:
                speed, blocked = 0, '전방 장애물'
            elif speed < 0 and rear is not None and rear < cfg.REAR_MIN_DIST:
                speed, blocked = 0, '후방 장애물'
        if 0 < abs(speed) < cfg.MIN_SPEED:      # 너무 느리면 모터가 돌지 않음
            speed = cfg.MIN_SPEED if speed > 0 else -cfg.MIN_SPEED

        self.hw.drive(speed, clip(steer + cfg.STEER_TRIM, -1.0, 1.0))

        jpg = None
        if frame is not None:
            ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
            if ok:
                jpg = buf.tobytes()
        with self._lock:
            if jpg is not None:
                self._jpeg = jpg
                self._jpeg_id += 1
            self._status = {
                'speed': speed, 'steer': round(steer, 2), 'connected': alive,
                'front': None if front is None else round(front),
                'rear': None if rear is None else round(rear),
                'lidar': None if sectors is None else {
                    'left': sectors.left and round(sectors.left),
                    'front': sectors.front and round(sectors.front),
                    'right': sectors.right and round(sectors.right)},
                'battery': self._battery, 'blocked': blocked, 'override': override,
                'max_speed': self.max_speed,
            }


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
  $('conn').textContent = '연결됨'; $('conn').style.color = 'var(--ok)';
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


def main():
    p = argparse.ArgumentParser(description='AutoCar III 원격 조종 (브라우저)')
    p.add_argument('--sim', action='store_true', help='PC 시뮬레이션 (pop 라이브러리 불필요)')
    p.add_argument('--port', type=int, default=8080)
    p.add_argument('--max-speed', type=int, default=60, help='브라우저에서 낼 수 있는 최대 속도 (0~99)')
    p.add_argument('--lidar', action='store_true', help='LiDAR 도 전방 장애물 판단에 사용')
    args = p.parse_args()

    cfg = Config()
    cfg.USE_LIDAR = args.lidar
    if args.sim:
        from hardware import SimCar
        hw = SimCar(cfg)
    else:
        from hardware import RealCar
        hw = RealCar(cfg)

    teleop = Teleop(hw, cfg, max_speed=int(clip(args.max_speed, cfg.MIN_SPEED, 99)))
    teleop.start()
    server = Server(('0.0.0.0', args.port), make_handler(teleop))
    print('[teleop] 브라우저에서 http://<AutoCar IP>:%d 에 접속하세요 (Ctrl+C 로 종료)' % args.port)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        teleop.stop()
        print('[teleop] 정지했습니다.')


if __name__ == '__main__':
    main()
    sys.stdout.flush()
    os._exit(0)     # pop 의 카메라/CAN 스레드가 남아 프로세스가 끝나지 않으므로 강제 종료
