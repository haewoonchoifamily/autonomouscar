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
  /cmd         ?speed=&steer=&override=&mode=&client=&stop=   -> 상태 JSON
  /status      상태 JSON (읽기 전용)
  /sensors     ?camera=0|1&ultrasonic=0|1&lidar=0|1 -> 상태 JSON
  /lidar       LiDAR 점 JSON
  /gear        ?set=P|D   주차/주행 (P 에서는 어떤 명령도 차를 움직이지 않음)
  /shutdown    ?confirm=1 AutoCar 전원 끄기
  /stream      카메라 MJPEG

표준 라이브러리만 사용합니다 (OpenCV 불필요).
"""
import json
import socket
import socketserver
import ssl
import sys
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from urllib.parse import parse_qs, urlparse


class Server(socketserver.ThreadingMixIn, HTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def handle_error(self, request, client_address):
        # 브라우저가 먼저 끊은 경우(Wi-Fi 끊김·창 닫기)는 정상이므로 로그를 남기지 않음
        # https 에서 브라우저가 자체 서명 인증서를 거절한 경우(ssl.SSLError)도 마찬가지
        if isinstance(sys.exc_info()[1], (BrokenPipeError, ConnectionResetError, ConnectionAbortedError,
                                          ssl.SSLError, socket.timeout)):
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
                    mine = link.command(float(q.get('speed', ['0'])[0]),
                                        float(q.get('steer', ['0'])[0]),
                                        q.get('override', ['0'])[0] == '1',
                                        q.get('mode', ['manual'])[0],
                                        q.get('overlay', ['0'])[0] == '1',
                                        client=q.get('client', [self.client_address[0]])[0][:40],
                                        stop=q.get('stop', ['0'])[0] == '1')
                except ValueError:
                    self.send_error(400)
                    return
                st = link.status()
                st['control'] = 'other' if mine is False else 'you'
                self._json(st)
            elif url.path == '/sensors':
                if not hasattr(link, 'set_sensors'):
                    self.send_error(404)
                    return
                link.set_sensors(dict((k, q[k][0] == '1')
                                      for k in ('camera', 'ultrasonic', 'lidar') if k in q))
                self._json(link.status())
            elif url.path == '/status':         # 읽기 전용 (조종권에 영향 없음)
                self._json(link.status())
            elif url.path == '/gear':
                if not hasattr(link, 'set_gear'):
                    self.send_error(404)
                    return
                link.set_gear(q.get('set', ['P'])[0], q.get('client', [self.client_address[0]])[0][:40])
                self._json(link.status())
            elif url.path == '/shutdown':
                if not hasattr(link, 'shutdown') or q.get('confirm', ['0'])[0] != '1':
                    self.send_error(404 if not hasattr(link, 'shutdown') else 400)
                    return
                ok, message = link.shutdown()
                self._json({'ok': ok, 'message': message})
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
  .modes { display:grid; grid-template-columns:repeat(3,1fr); gap:6px; margin-top:12px; }
  .modes button { height:38px; border:1px solid var(--line); border-radius:8px; background:var(--bg);
                  color:var(--text); font:600 13px system-ui, "Malgun Gothic", sans-serif; cursor:pointer; }
  .modes button.on { background:var(--accent); border-color:var(--accent); }
  .gobtn { display:none; width:100%; height:64px; margin-top:12px; border:0; border-radius:10px; cursor:pointer;
           background:var(--ok); color:#06210d; font:700 18px system-ui, "Malgun Gothic", sans-serif; }
  .gobtn.running { background:var(--stop); color:#fff; }
  .assist { margin-top:10px; font-size:13px; color:var(--dim); min-height:2.8em; line-height:1.4; }
  .assist b { color:var(--text); }
  .notice { position:absolute; top:10px; right:10px; padding:4px 10px; border-radius:8px; background:var(--warn);
            color:#201400; font-weight:700; font-size:13px; display:none; }
  .gear { display:grid; grid-template-columns:1fr 1fr; gap:8px; margin-top:12px; }
  .gear button { height:52px; border:2px solid var(--line); border-radius:10px; background:var(--bg); color:var(--dim);
                 font:800 18px system-ui, "Malgun Gothic", sans-serif; cursor:pointer; }
  .gear button[data-gear=P].on { background:var(--warn); border-color:var(--warn); color:#201400; }
  .gear button[data-gear=D].on { background:var(--ok); border-color:var(--ok); color:#06210d; }
  .parkmsg { display:none; margin-top:8px; font-size:13px; color:var(--warn); }
  body.parked .parkmsg { display:block; }
  body.parked #driveUI { opacity:.35; pointer-events:none; }
  .danger { width:100%; height:40px; margin-top:16px; border:1px solid var(--stop); border-radius:8px;
            background:transparent; color:var(--stop); font:600 14px system-ui, "Malgun Gothic", sans-serif; cursor:pointer; }
  .inputs { display:flex; align-items:center; gap:10px; margin-top:12px; }
  .seg { display:grid; grid-template-columns:1fr 1fr; gap:6px; flex:1; }
  .seg button { height:34px; border:1px solid var(--line); border-radius:8px; background:var(--bg); color:var(--text);
                font:600 13px system-ui, "Malgun Gothic", sans-serif; cursor:pointer; }
  .seg button.on { background:var(--accent); border-color:var(--accent); }
  .tilt { margin-top:12px; }
  .tiltrow { display:flex; gap:12px; align-items:flex-start; }
  .tiltbox { width:110px; height:110px; flex:none; background:var(--bg); border:1px solid var(--line);
             border-radius:10px; position:relative; }
  .tiltbox::before, .tiltbox::after { content:""; position:absolute; background:var(--line); }
  .tiltbox::before { left:50%; top:8px; bottom:8px; width:1px; }
  .tiltbox::after { top:50%; left:8px; right:8px; height:1px; }
  .tiltbox i { position:absolute; width:18px; height:18px; margin:-9px 0 0 -9px; border-radius:50%;
               background:var(--accent); left:50%; top:50%; z-index:1; }
  .tiltinfo { flex:1; min-width:0; font-size:13px; }
  .tiltinfo label { margin-top:6px; }
  .small { height:32px; padding:0 12px; margin-top:6px; border:1px solid var(--line); border-radius:8px;
           background:var(--bg); color:var(--text); cursor:pointer; font:600 13px system-ui, "Malgun Gothic", sans-serif; }
  .holdbtn { width:100%; height:72px; margin-top:12px; border:0; border-radius:12px; background:var(--accent);
             color:#fff; font:700 17px system-ui, "Malgun Gothic", sans-serif; touch-action:none; user-select:none; }
  .holdbtn.on { background:var(--ok); color:#06210d; }
  .tiltmsg a { color:var(--accent); word-break:break-all; }
  .bar { height:8px; background:var(--bg); border-radius:4px; margin-top:10px; position:relative; }
  .bar i { position:absolute; top:0; bottom:0; left:50%; width:3px; background:var(--accent); border-radius:2px; }
</style></head>
<body class="parked"><main>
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
        <div class="notice" id="notice"></div>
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
    <div class="gear" id="gear">
      <button data-gear="P" class="on">P 주차</button>
      <button data-gear="D">D 주행</button>
    </div>
    <div class="parkmsg" id="parkmsg">주차(P) 중 — 어떤 명령도 차를 움직이지 않습니다. 운전하려면 D 를 누르세요.</div>
    <div id="driveUI">
    <div class="modes" id="modes">
      <button data-mode="manual" class="on">수동</button>
      <button data-mode="auto">자동 주행</button>
      <button data-mode="laser">레이저 추적</button>
    </div>
    <div class="inputs" id="inputs">
      <span class="muted">조작</span>
      <div class="seg"><button data-input="keys" class="on">키·버튼</button><button data-input="tilt">기울기</button></div>
    </div>
    <div class="bar"><i id="steerbar"></i></div>
    <button class="gobtn" id="go">출발</button>
    <div class="tilt" id="tiltPanel" style="display:none">
      <div class="tiltrow">
        <div class="tiltbox" title="위 = 앞으로 기울임"><i id="tiltDot"></i></div>
        <div class="tiltinfo">
          <div id="tiltVal" class="muted">-</div>
          <button class="small" id="tiltZero">지금 자세를 기준으로</button>
          <label class="row"><span>앞뒤 반대</span><input type="checkbox" id="tiltInvFB"></label>
          <label class="row"><span>좌우 반대</span><input type="checkbox" id="tiltInvLR"></label>
        </div>
      </div>
      <div class="muted tiltmsg" id="tiltMsg" style="margin-top:8px"></div>
      <button class="holdbtn" id="tiltHold">누르고 있는 동안 기울여서 주행</button>
    </div>
    <div class="assist" id="assist"></div>
    <div class="pad" id="pad">
      <span></span><button data-k="up">▲</button><span></span>
      <button data-k="left">◀</button><button class="stopbtn" data-k="stop">정지</button><button data-k="right">▶</button>
      <span></span><button data-k="down">▼</button><span></span>
    </div>
    <label><span class="row"><span>최대 속도</span><b id="speedv"></b></span>
      <input type="range" id="speed" min="25" max="99" value="40"></label>
    <label><span class="row"><span>조향 크기</span><b id="steerv"></b></span>
      <input type="range" id="steer" min="20" max="100" value="80"></label>
    <label class="row"><span>장애물 정지 끄기 (주의)</span><input type="checkbox" id="override"></label>
    <label class="row"><span>수동에서도 영상 분석 표시</span><input type="checkbox" id="overlay"></label>
    </div>
    <div class="keys"><kbd>↑</kbd><kbd>W</kbd> 전진 · <kbd>↓</kbd><kbd>S</kbd> 후진 ·
      <kbd>←</kbd><kbd>A</kbd> / <kbd>→</kbd><kbd>D</kbd> 조향 · <kbd>Space</kbd> 정지<br>
      자동 주행·레이저 추적: <kbd>Enter</kbd> 출발/정지<br>
      창을 벗어나거나 연결이 끊기면 차가 자동으로 멈춥니다.</div>
    <button class="danger" id="shutdown">시스템 종료 (AutoCar 전원 끄기)</button>
    <div class="muted" id="shutmsg" style="margin-top:6px"></div>
  </section>
</main>
<script>
const held = new Set();
const keymap = {ArrowUp:'up', KeyW:'up', ArrowDown:'down', KeyS:'down',
                ArrowLeft:'left', KeyA:'left', ArrowRight:'right', KeyD:'right', Space:'stop'};
const $ = id => document.getElementById(id);
let steer = 0, stopUntil = 0, inflight = false, last = null;
let mode = 'manual', running = false;     // running: 자동 모드에서 '출발' 상태
let inputMode = 'keys';                   // 수동 조작 방식: keys | tilt
const store = {                           // 이 기기에만 기억 (사생활 모드 등에서 실패해도 동작)
  get(k, d) { try { const v = localStorage.getItem('autocar-' + k); return v == null ? d : v; } catch (e) { return d; } },
  set(k, v) { try { localStorage.setItem('autocar-' + k, v); } catch (e) {} },
};
const clientId = store.get('client', '') || Math.random().toString(36).slice(2, 10);
store.set('client', clientId);

// ------------------------------------------------------------------ 기어 (P 주차 / D 주행)
function sendGear(g) {
  if (g === 'P') { held.clear(); setRunning(false); tiltHeld = false; }
  fetch(`/gear?set=${g}&client=${clientId}`, {cache: 'no-store'}).then(r => r.json()).then(show).catch(() => {});
}
document.querySelectorAll('#gear button').forEach(b => b.addEventListener('click', () => sendGear(b.dataset.gear)));
function showGear(g) {
  document.querySelectorAll('#gear button').forEach(b => b.classList.toggle('on', b.dataset.gear === g));
  document.body.classList.toggle('parked', g !== 'D');
  if (g !== 'D' && running) setRunning(false);
}

// ------------------------------------------------------------------ 시스템 종료
$('shutdown').addEventListener('click', () => {
  if (!confirm('AutoCar 전원을 끌까요?\n차가 주차(P)로 바뀌고 Jetson 이 종료됩니다. 다시 켜려면 전원 스위치를 눌러야 합니다.')) return;
  $('shutmsg').textContent = '종료 요청 중…';
  fetch('/shutdown?confirm=1', {cache: 'no-store'}).then(r => r.json())
    .then(r => { $('shutmsg').textContent = r.message; })
    .catch(() => { $('shutmsg').textContent = '응답 없음 — 이미 꺼지는 중일 수 있습니다.'; });
});

// ------------------------------------------------------------------ 주행 모드
function setRunning(on) {
  running = on && mode !== 'manual';
  $('go').textContent = running ? '정지' : '출발';
  $('go').classList.toggle('running', running);
}
function layout() {
  const manual = mode === 'manual';
  $('inputs').style.display = manual ? '' : 'none';
  $('pad').style.display = manual && inputMode === 'keys' ? '' : 'none';
  $('tiltPanel').style.display = manual && inputMode === 'tilt' ? '' : 'none';
  $('go').style.display = manual ? 'none' : 'block';
}
function setMode(m) {
  mode = m; held.clear(); setRunning(false); tiltHeld = false;
  document.querySelectorAll('#modes button').forEach(b => b.classList.toggle('on', b.dataset.mode === m));
  $('assist').textContent = '';
  layout();
}
document.querySelectorAll('#modes button').forEach(b => b.addEventListener('click', () => setMode(b.dataset.mode)));
$('go').addEventListener('click', () => setRunning(!running));

// ------------------------------------------------------------------ 운전 (키·버튼)
function hardStop() {           // 정지 버튼·Space: 누가 운전 중이든 멈춤
  held.clear(); setRunning(false); tiltHeld = false;
  stopUntil = Date.now() + 500;
  document.querySelectorAll('.pad button[data-k]').forEach(b => b.classList.remove('on'));
}
function softStop() {           // 창을 벗어남: 이 기기의 입력만 놓음 (다른 기기 운전은 방해하지 않음)
  held.clear(); setRunning(false); tiltHeld = false; $('tiltHold').classList.remove('on');
  document.querySelectorAll('.pad button[data-k]').forEach(b => b.classList.remove('on'));
}
function press(k, on) {
  if (k === 'stop') { if (on) hardStop(); return; }
  if (mode !== 'manual') return;
  if (on) held.add(k); else held.delete(k);
  document.querySelectorAll('.pad button[data-k]').forEach(b => b.classList.toggle('on', held.has(b.dataset.k)));
}
addEventListener('keydown', e => {
  if (e.target.matches && e.target.matches('input[type=checkbox]') && e.code === 'Space') return;
  if (e.code === 'Enter' && mode !== 'manual' && !e.repeat) { setRunning(!running); e.preventDefault(); return; }
  const k = keymap[e.code]; if (k) { press(k, true); e.preventDefault(); }
});
addEventListener('keyup', e => { const k = keymap[e.code]; if (k) { press(k, false); e.preventDefault(); } });
addEventListener('blur', softStop);
document.addEventListener('visibilitychange', () => { if (document.hidden) softStop(); });
document.querySelectorAll('.pad button[data-k]').forEach(b => {
  const k = b.dataset.k;
  b.addEventListener('pointerdown', e => { b.setPointerCapture(e.pointerId); press(k, true); });
  ['pointerup', 'pointercancel', 'lostpointercapture'].forEach(t => b.addEventListener(t, () => press(k, false)));
});
const showSliders = () => { $('speedv').textContent = $('speed').value; $('steerv').textContent = $('steer').value + '%'; };
$('speed').oninput = showSliders; $('steer').oninput = showSliders; showSliders();

// ------------------------------------------------------------------ 운전 (기울기 센서)
// 휴대폰을 앞으로 기울이면 전진, 뒤로 기울이면 후진, 좌우로 기울이면 조향.
// '누르고 있는 동안' 버튼을 누르고 있을 때만 움직입니다 (주머니 속에서 움직이지 않도록).
const tilt = {listening: false, ok: false, b: null, g: null, b0: null, g0: null, fb: 0, lr: 0, angle: null};
let tiltHeld = false;
const TILT = {deadFB: 8, fullFB: 30, deadLR: 5, fullLR: 35};      // 도(°)
function screenAngle() {
  const a = (screen.orientation && screen.orientation.angle) || window.orientation || 0;
  return ((a % 360) + 360) % 360;
}
function zeroTilt() { tilt.b0 = tilt.b; tilt.g0 = tilt.g; tilt.angle = screenAngle(); }
function onOrient(e) {
  if (e.beta == null || e.gamma == null) return;
  tilt.ok = true; tilt.b = e.beta; tilt.g = e.gamma;
  if (tilt.b0 == null || tilt.angle !== screenAngle()) zeroTilt();   // 화면을 돌리면 기준 다시 잡기
  const db = tilt.b - tilt.b0, dg = tilt.g - tilt.g0, a = screenAngle();
  let fb, lr;                        // fb: + 앞으로 기울임, lr: + 오른쪽으로 기울임
  if (a === 90) { fb = dg; lr = db; }
  else if (a === 270) { fb = -dg; lr = -db; }
  else if (a === 180) { fb = db; lr = -dg; }
  else { fb = -db; lr = dg; }
  if ($('tiltInvFB').checked) fb = -fb;
  if ($('tiltInvLR').checked) lr = -lr;
  tilt.fb = fb; tilt.lr = lr;
  const c = v => Math.max(-1, Math.min(1, v / 40));
  $('tiltDot').style.left = (50 + c(lr) * 42) + '%';
  $('tiltDot').style.top = (50 - c(fb) * 42) + '%';
  $('tiltVal').textContent = `${fb >= 0 ? '앞' : '뒤'} ${Math.abs(fb).toFixed(0)}° · ${lr >= 0 ? '오른쪽' : '왼쪽'} ${Math.abs(lr).toFixed(0)}°`;
}
function tiltAmount(v, dead, full) {
  const m = Math.abs(v);
  return m < dead ? 0 : Math.sign(v) * Math.min(1, (m - dead) / (full - dead));
}
async function enableTilt() {
  const msg = t => { $('tiltMsg').innerHTML = t; };
  if (!window.isSecureContext) {
    const url = `https://${location.hostname}:${(last && last.https_port) || 8443}`;
    msg(`휴대폰 브라우저는 <b>https 주소</b>에서만 기울기 센서를 허용합니다. <a href="${url}">${url}</a> 로 접속하세요` +
        ` (인증서 경고가 나오면 '고급 → 계속').`);
    return;
  }
  if (typeof DeviceOrientationEvent === 'undefined') { msg('이 기기에는 기울기 센서가 없습니다.'); return; }
  if (typeof DeviceOrientationEvent.requestPermission === 'function') {       // iPhone
    try {
      if (await DeviceOrientationEvent.requestPermission() !== 'granted') { msg('기울기 센서 권한이 거부되었습니다.'); return; }
    } catch (e) { msg('기울기 센서 권한을 받으려면 화면의 버튼을 눌러 주세요.'); return; }
  }
  if (!tilt.listening) { addEventListener('deviceorientation', onOrient); tilt.listening = true; }
  msg('휴대폰을 편하게 든 자세가 기준입니다. 버튼을 누른 채 앞뒤·좌우로 기울이세요.');
  setTimeout(() => { if (!tilt.ok) msg('센서 값이 들어오지 않습니다. 휴대폰에서 열었는지 확인하세요 (PC 에는 기울기 센서가 없음).'); }, 1500);
}
function setInput(m) {
  inputMode = m; store.set('input', m); held.clear(); tiltHeld = false;
  document.querySelectorAll('#inputs button').forEach(b => b.classList.toggle('on', b.dataset.input === m));
  layout();
  if (m === 'tilt') enableTilt();
}
document.querySelectorAll('#inputs button').forEach(b => b.addEventListener('click', () => setInput(b.dataset.input)));
$('tiltZero').addEventListener('click', () => { if (tilt.ok) zeroTilt(); });
['tiltInvFB', 'tiltInvLR'].forEach(id => {
  $(id).checked = store.get(id, '0') === '1';
  $(id).addEventListener('change', () => store.set(id, $(id).checked ? '1' : '0'));
});
const hold = $('tiltHold');
hold.addEventListener('pointerdown', e => { hold.setPointerCapture(e.pointerId); tiltHeld = true; hold.classList.add('on'); });
['pointerup', 'pointercancel', 'lostpointercapture'].forEach(t =>
  hold.addEventListener(t, () => { tiltHeld = false; hold.classList.remove('on'); }));
hold.addEventListener('contextmenu', e => e.preventDefault());

// ------------------------------------------------------------------ 명령 전송 (0.1초마다)
function tick() {
  const maxSpd = +$('speed').value, maxSteer = $('steer').value / 100;
  const stopping = Date.now() < stopUntil;
  let target = 0, speed = 0;
  if (mode === 'manual' && inputMode === 'tilt') {
    if (tiltHeld && tilt.ok && !stopping) {
      speed = Math.round(tiltAmount(tilt.fb, TILT.deadFB, TILT.fullFB) * maxSpd);
      target = tiltAmount(tilt.lr, TILT.deadLR, TILT.fullLR);
    }
  } else {
    const fwd = !stopping && held.has('up'), back = !stopping && held.has('down');
    target = (held.has('right') ? 1 : 0) - (held.has('left') ? 1 : 0);
    speed = fwd === back ? 0 : (fwd ? maxSpd : -maxSpd);
  }
  steer += Math.max(-0.25, Math.min(0.25, target * maxSteer - steer));   // 부드럽게 꺾기
  if (mode !== 'manual') { speed = running ? maxSpd : 0; steer = 0; }   // 자동: 조향은 차가 결정
  else $('steerbar').style.left = (50 + steer * 48) + '%';
  if (document.body.classList.contains('parked')) { speed = 0; steer = 0; }
  if (inflight) return;
  inflight = true;
  fetch(`/cmd?speed=${speed}&steer=${steer.toFixed(2)}&override=${$('override').checked ? 1 : 0}` +
        `&mode=${mode}&overlay=${$('overlay').checked ? 1 : 0}&client=${clientId}` +
        (stopping ? '&stop=1' : ''), {cache: 'no-store'})
    .then(r => r.json()).then(show).catch(() => offline())
    .finally(() => { inflight = false; });
}
setInput(store.get('input', 'keys') === 'tilt' ? 'tilt' : 'keys');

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
  else if (s.control === 'other') {
    $('conn').textContent = '보기 전용 — 다른 기기가 운전 중';
    $('conn').style.color = 'var(--warn)';
  } else {
    $('conn').textContent = s.rtt_ms == null ? '연결됨' : `블루투스 ${s.rtt_ms}ms`;
    $('conn').style.color = 'var(--ok)';
  }
  if (s.gear) showGear(s.gear);
  $('spd').textContent = s.speed;
  $('front').textContent = fmt(s.front);
  $('bat').textContent = s.battery == null ? '-' : s.battery.toFixed(1);
  $('alert').textContent = s.blocked ? s.blocked + ' — 정지' : '';
  $('alert').style.display = s.blocked ? 'block' : 'none';
  if (s.max_speed && $('speed').max != s.max_speed) { $('speed').max = s.max_speed; showSliders(); }

  // 보조 주행 상태
  const a = s.assist;
  $('notice').textContent = a && a.slow ? a.slow : '';
  $('notice').style.display = a && a.slow ? 'block' : 'none';
  if (mode !== 'manual') $('steerbar').style.left = (50 + (s.steer || 0) * 48) + '%';
  if (a && mode !== 'manual' && s.mode === mode) {
    if (a.arrived && running) setRunning(false);      // 도착하면 다음 목표를 위해 '출발' 대기
    const parts = [`<b>${a.state || ''}</b>`];
    if (a.line) parts.push(`기준선 ${a.line.found ? '찾음' : '없음'} (신뢰도 ${a.line.confidence})`);
    if (a.walls && (a.walls.left != null || a.walls.right != null))
      parts.push(`벽 좌 ${fmt(a.walls.left)} / 우 ${fmt(a.walls.right)} cm`);
    if (mode === 'laser') parts.push(a.laser ? `레이저 점 x ${a.laser.x}, 아래로 ${Math.round(a.laser.y * 100)}%` : '레이저 점 안 보임');
    parts.push(`조향 ${(s.steer || 0) >= 0 ? '+' : ''}${(s.steer || 0).toFixed(2)}`);
    $('assist').innerHTML = parts.join('<br>');
  }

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
  if (!g.rear) w.push('후방 장애물 감지 꺼짐 (초음파·LiDAR 모두 꺼짐)');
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
