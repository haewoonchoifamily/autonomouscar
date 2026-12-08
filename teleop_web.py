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
  /gps         GPS 위치·궤적 JSON (?clear=1 이면 궤적 지우기)
  /stream2     먼 거리 웹캠 MJPEG (먼 기준선 분석 표시)
  /stream3     깊이 카메라 MJPEG (컬러 | 깊이 색 그림)
  /pid         ?source=line|lidar|laser|ai&kp=&ki=&kd=   조향 PID 게인 보기·바꾸기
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
                                      for k in ('camera', 'ultrasonic', 'lidar', 'webcam', 'depth', 'gps') if k in q))
                self._json(link.status())
            elif url.path == '/status':         # 읽기 전용 (조종권에 영향 없음)
                self._json(link.status())
            elif url.path == '/gear':
                if not hasattr(link, 'set_gear'):
                    self.send_error(404)
                    return
                link.set_gear(q.get('set', ['P'])[0], q.get('client', [self.client_address[0]])[0][:40])
                self._json(link.status())
            elif url.path == '/pid':
                if not hasattr(link, 'set_pid'):
                    self.send_error(404)
                    return
                if 'source' in q:
                    try:
                        vals = [float(q[k][0]) for k in ('kp', 'ki', 'kd')]
                    except (KeyError, ValueError):
                        self.send_error(400)
                        return
                    link.set_pid(q['source'][0], *vals)
                self._json({'gains': link.pid_gains()})
            elif url.path == '/shutdown':
                if not hasattr(link, 'shutdown') or q.get('confirm', ['0'])[0] != '1':
                    self.send_error(404 if not hasattr(link, 'shutdown') else 400)
                    return
                ok, message = link.shutdown()
                self._json({'ok': ok, 'message': message})
            elif url.path == '/gps':
                if not hasattr(link, 'gps_view'):
                    self.send_error(404)
                    return
                if q.get('clear', ['0'])[0] == '1':
                    link.gps_clear()
                self._json(link.gps_view())
            elif url.path == '/lidar':
                if not hasattr(link, 'lidar_view'):
                    self.send_error(404)
                    return
                self._json(link.lidar_view())
            elif url.path == '/stream':
                self._stream(link.jpeg)
            elif url.path == '/stream3':
                if not hasattr(link, 'depth_jpeg'):
                    self.send_error(404)
                    return
                self._stream(link.depth_jpeg, period=0.05)
            elif url.path == '/stream2':
                if not hasattr(link, 'webcam_jpeg'):
                    self.send_error(404)
                    return
                self._stream(link.webcam_jpeg, period=0.06)
            else:
                self.send_error(404)

        def _stream(self, getter, period=0.0):
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            last = -1
            try:
                while True:
                    fid, jpg = getter()
                    if jpg is None or fid == last:
                        time.sleep(0.02)
                        continue
                    last = fid
                    if period:
                        time.sleep(period)          # 웹캠은 약 15fps 로 보냄 (대역폭·CPU 절약)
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
  .cam canvas.camPath { position:absolute; inset:0; width:100%; height:100%; aspect-ratio:auto;
                        background:transparent; border-radius:0; cursor:default; pointer-events:none; }
  canvas#view3d { aspect-ratio:16/9; cursor:default; }
  .cam.webcam { aspect-ratio:4/3; width:min(100%, 60vh); }
  .cam.depcam { aspect-ratio:848/240; width:100%; }
  .cam.main169 { aspect-ratio:16/9; width:100%; }
  #gpsMap { height:280px; border-radius:8px; overflow:hidden; background:var(--bg); position:relative; }
  #gpsMap canvas { position:absolute; inset:0; width:100%; height:100%; aspect-ratio:auto; cursor:default; }
  .gpsgrid { display:grid; grid-template-columns:repeat(4,1fr); gap:6px; margin-top:8px; text-align:center; }
  .gpsgrid div { background:var(--bg); border-radius:6px; padding:4px; }
  .gpsgrid b { display:block; font-variant-numeric:tabular-nums; font-size:13px; }
  .gpsgrid span { color:var(--dim); font-size:11px; }
  @media (max-width: 560px) { .gpsgrid { grid-template-columns:repeat(2,1fr); } }
  .gpsbar { display:flex; gap:8px; align-items:center; margin-top:8px; flex-wrap:wrap; }
  .gpsbar a { color:var(--accent); font-size:12px; }
  .gpsbar button { padding:4px 10px; font-size:12px; }
  .leaflet-container { background:#1b1f24; }
  .legend { display:flex; flex-wrap:wrap; gap:4px 12px; margin-top:8px; color:var(--dim); font-size:12px; }
  .legend i { display:inline-block; width:10px; height:10px; border-radius:2px; margin-right:4px; vertical-align:-1px; }
  .pidbox { margin-top:12px; border-top:1px solid var(--line); padding-top:10px; }
  .pidbox summary { cursor:pointer; font-weight:600; font-size:14px; margin-bottom:8px; }
  .pidbox select, .pidbox input { background:var(--bg); color:var(--text); border:1px solid var(--line);
                                  border-radius:6px; padding:4px 6px; font:inherit; }
  .pidgrid { display:grid; grid-template-columns:repeat(3,1fr); gap:6px; margin:8px 0; }
  .pidgrid label { display:flex; flex-direction:column; gap:2px; font-size:12px; color:var(--dim); }
  .pidgrid input { width:100%; }
  #pidApply { background:var(--accent); color:#fff; border:0; border-radius:6px; padding:6px 14px; cursor:pointer; }
  .pidnow { margin-top:8px; font-variant-numeric:tabular-nums; }
  .chk { display:flex; align-items:center; gap:6px; color:var(--dim); font-size:12px; cursor:pointer; }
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
  .modes { display:grid; grid-template-columns:repeat(auto-fit,minmax(72px,1fr)); gap:6px; margin-top:12px; }
  .modes button { height:38px; border:1px solid var(--line); border-radius:8px; background:var(--bg);
                  color:var(--text); font:600 13px system-ui, "Malgun Gothic", sans-serif; cursor:pointer; }
  .modes button.on { background:var(--accent); border-color:var(--accent); }
  .modes button:disabled { opacity:.4; cursor:not-allowed; }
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
        <h2 id="camTitle">카메라</h2>
        <label class="switch sensor-ui" title="카메라 켜기/끄기"><input type="checkbox" data-sensor="camera" checked><span></span></label>
        <div class="info" id="camInfo"></div>
      </div>
      <div class="cam" id="camBox">
        <img id="cam" src="/stream" alt="AutoCar 카메라">
        <canvas class="camPath" id="camPath"></canvas>
        <div class="offmask" id="camOff">카메라 꺼짐</div>
        <div class="badge" id="conn">연결 중…</div>
        <div class="notice" id="notice"></div>
        <div class="alert" id="alert"></div>
      </div>
    </section>

    <section class="card sensor-ui" id="depCard">
      <div class="head">
        <h2>깊이 카메라 (RealSense)</h2>
        <label class="switch" title="깊이 카메라 켜기/끄기"><input type="checkbox" data-sensor="depth" checked><span></span></label>
        <div class="info" id="depInfo"></div>
      </div>
      <div class="cam depcam">
        <img id="dep" alt="깊이 카메라">
        <div class="offmask" id="depOff">깊이 카메라 꺼짐</div>
      </div>
      <div class="muted" style="margin-top:8px">깊이 (빨강 = 멀리, 파랑 = 가까이, 검정 = 측정 안 됨). 흰 상자 안에서 가장 가까운 거리를 앞 거리로 표시하고, 장애물 정지·1 m 감속에도 씁니다 (약 45 cm 보다 가까우면 못 재서 그때는 바로 정지).</div>
    </section>

    <section class="card sensor-ui" id="webCard">
      <div class="head">
        <h2>웹캠 (먼 거리)</h2>
        <label class="switch" title="웹캠 켜기/끄기"><input type="checkbox" data-sensor="webcam" checked><span></span></label>
        <div class="info" id="webInfo"></div>
      </div>
      <div class="cam webcam">
        <img id="web" alt="먼 거리 웹캠">
        <div class="offmask" id="webOff">웹캠 꺼짐</div>
      </div>
      <div class="muted" id="farInfo" style="margin-top:8px"></div>
    </section>

    <section class="card">
      <div class="head">
        <h2>주행 화면</h2>
        <label class="chk" title="카메라 영상 위에 예상 경로를 겹쳐 그림"><input type="checkbox" id="camPathOn" checked>카메라에 경로</label>
        <div class="info" id="viewInfo"></div>
      </div>
      <canvas id="view3d" width="640" height="360"></canvas>
      <div class="legend">
        <span><i style="background:var(--accent)"></i>가려는 경로</span>
        <span><i style="background:var(--stop)"></i>경로 위 · 정지 거리</span>
        <span><i style="background:var(--warn)"></i>경로 위 · 감속 구역</span>
        <span><i style="background:#e8d44d"></i>경로 위 · 먼 곳</span>
        <span><i style="background:#8a93a0"></i>경로 밖</span>
        <span><i style="background:#a46cf0"></i>LiDAR 점</span>
        <span><i style="background:#3fd07a"></i>웹캠이 본 먼 기준선</span>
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
    <section class="card sensor-ui" id="gpsCard">
      <div class="head">
        <h2>GPS</h2>
        <label class="switch" title="GPS 켜기/끄기"><input type="checkbox" data-sensor="gps" checked><span></span></label>
        <div class="info" id="gpsInfo"></div>
      </div>
      <div id="gpsMap"><canvas id="gpsCanvas"></canvas></div>
      <div class="gpsgrid">
        <div><b id="gpsLat">-</b><span>위도</span></div>
        <div><b id="gpsLon">-</b><span>경도</span></div>
        <div><b id="gpsSpd">-</b><span>속도 km/h</span></div>
        <div><b id="gpsCrs">-</b><span>진행 방향</span></div>
        <div><b id="gpsSat">-</b><span>위성 (사용/보임)</span></div>
        <div><b id="gpsHdop">-</b><span>HDOP (작을수록 정확)</span></div>
        <div><b id="gpsAlt">-</b><span>고도 m</span></div>
        <div><b id="gpsTrk">-</b><span>궤적 점</span></div>
      </div>
      <div class="gpsbar">
        <button id="gpsClear" title="화면의 지나온 궤적을 지움 (기록 파일은 그대로)">궤적 지우기</button>
        <label class="chk"><input type="checkbox" id="gpsFollow" checked>차 따라가기</label>
        <a id="gpsLink" target="_blank" rel="noopener" href="#" hidden>지도 앱에서 열기</a>
        <span class="muted" id="gpsNote"></span>
      </div>
    </section>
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
      <button data-mode="auto" title="규칙 기반: OpenCV 기준선 + LiDAR 가운데 유지">자동(일반)</button>
      <button data-mode="ai" id="aiBtn" title="학습한 트랙 모델(Track_Model.h5)이 조향을 예측">AI 주행</button>
      <button data-mode="laser">레이저 추적</button>
      <button data-mode="depth" id="depthBtn" title="초음파·카메라·LiDAR 를 끄고 RealSense 깊이 카메라만으로 장애물을 피해 주행">깊이 주행</button>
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
      <button data-k="ul" title="전진 + 왼쪽 (Q)">◤</button><button data-k="up" title="전진 (↑, W)">▲</button><button data-k="ur" title="전진 + 오른쪽 (E)">◥</button>
      <button data-k="left">◀</button><button class="stopbtn" data-k="stop">정지</button><button data-k="right">▶</button>
      <button data-k="dl" title="후진 + 왼쪽 (Z)">◣</button><button data-k="down" title="후진 (↓, S)">▼</button><button data-k="dr" title="후진 + 오른쪽 (C)">◢</button>
    </div>
    <label><span class="row"><span>최대 속도</span><b id="speedv"></b></span>
      <input type="range" id="speed" min="25" max="99" value="40"></label>
    <label><span class="row"><span>조향 크기</span><b id="steerv"></b></span>
      <input type="range" id="steer" min="20" max="100" value="80"></label>
    <label class="row"><span>장애물 정지 끄기 (주의)</span><input type="checkbox" id="override"></label>
    <label class="row"><span>수동에서도 영상 분석 표시</span><input type="checkbox" id="overlay"></label>
    <details class="pidbox" id="pidbox">
      <summary>조향 PID (자동·레이저·AI)</summary>
      <div class="row"><span class="muted">대상</span>
        <select id="pidSrc">
          <option value="line">카메라 기준선</option><option value="lidar">LiDAR 가운데</option>
          <option value="laser">레이저 점</option><option value="ai">AI 모델</option>
          <option value="far" id="pidFarOpt" hidden>웹캠 먼 기준선</option>
          <option value="depth">깊이 주행</option>
        </select></div>
      <div class="pidgrid">
        <label>Kp<input type="number" id="pidKp" step="0.05" min="0" max="10"></label>
        <label>Ki<input type="number" id="pidKi" step="0.01" min="0" max="10"></label>
        <label>Kd<input type="number" id="pidKd" step="0.01" min="0" max="10"></label>
      </div>
      <button type="button" id="pidApply">적용</button> <span class="muted" id="pidMsg"></span>
      <div class="muted pidnow" id="pidNow">출발하면 P·I·D 값이 여기 보입니다.</div>
    </details>
    </div>
    <div class="keys"><kbd>↑</kbd><kbd>W</kbd> 전진 · <kbd>↓</kbd><kbd>S</kbd> 후진 ·
      <kbd>←</kbd><kbd>A</kbd> / <kbd>→</kbd><kbd>D</kbd> 조향 · <kbd>Space</kbd> 정지<br>
      대각선: <kbd>Q</kbd> 전진+좌 · <kbd>E</kbd> 전진+우 · <kbd>Z</kbd> 후진+좌 · <kbd>C</kbd> 후진+우<br>
      자동 주행·레이저 추적: <kbd>Enter</kbd> 출발/정지<br>
      창을 벗어나거나 연결이 끊기면 차가 자동으로 멈춥니다.</div>
    <button class="danger" id="shutdown">시스템 종료 (AutoCar 전원 끄기)</button>
    <div class="muted" id="shutmsg" style="margin-top:6px"></div>
  </section>
</main>
<script>
const held = new Set();
const keymap = {ArrowUp:'up', KeyW:'up', ArrowDown:'down', KeyS:'down',
                ArrowLeft:'left', KeyA:'left', ArrowRight:'right', KeyD:'right', Space:'stop',
                KeyQ:'ul', KeyE:'ur', KeyZ:'dl', KeyC:'dr'};     // 대각선: 전/후진 + 최대 조향
// 대각선 버튼은 앞/뒤와 좌/우를 함께 누른 것과 같음
const HAS = {up: ['up', 'ul', 'ur'], down: ['down', 'dl', 'dr'], left: ['left', 'ul', 'dl'], right: ['right', 'ur', 'dr']};
const isHeld = dir => HAS[dir].some(k => held.has(k));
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
    const fwd = !stopping && isHeld('up'), back = !stopping && isHeld('down');
    target = (isHeld('right') ? 1 : 0) - (isHeld('left') ? 1 : 0);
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
  draw3d(); drawCamPath();
  showPid(s.pid);
  if (s.link_down) offline();
  else if (s.control === 'other') {
    $('conn').textContent = '보기 전용 — 다른 기기가 운전 중';
    $('conn').style.color = 'var(--warn)';
  } else {
    $('conn').textContent = s.rtt_ms == null ? '연결됨' : `블루투스 ${s.rtt_ms}ms`;
    $('conn').style.color = 'var(--ok)';
  }
  if (s.gear) showGear(s.gear);
  if (s.ai) {                              // 모델 파일이 없으면 AI 주행 버튼을 끔
    $('aiBtn').disabled = s.ai.state === 'missing';
    $('aiBtn').title = s.ai.state === 'missing'
      ? `AI 모델 파일(${s.ai.model})이 차에 없습니다 — 매뉴얼 10장에서 학습해 teleop.py 옆에 두세요`
      : '학습한 트랙 모델이 조향을 예측 (처음 고를 때 수십 초 로딩)';
  }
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
    if (mode === 'depth' && s.dnav) {
      const d = s.dnav;
      parts.push(`깊이: 고른 방향 ${d.theta >= 0 ? '+' : ''}${d.theta}° · 여유 ${d.clear} cm · 정면 ${d.front} cm · 장애물 점 ${d.n_obst} · 카메라 높이 ${d.floor_cm == null ? '-' : d.floor_cm + ' cm'}`);
      parts.push('초음파·카메라·LiDAR 꺼짐 (다른 모드로 바꾸면 원래대로)');
    }
    if (mode === 'ai' && s.ai) {
      const ai = s.ai;
      const st = {missing: '모델 없음', idle: '대기', loading: '불러오는 중', ready: '준비됨', error: '오류'}[ai.state] || ai.state;
      parts.push(`AI 모델 ${ai.model}: ${st}` + (ai.state === 'ready' ? ` · ${fmt(ai.fps)} fps · 추론 ${fmt(ai.infer_ms)} ms` : '') +
                 (ai.detail ? ` (${ai.detail})` : ''));
    }
    if (mode === 'laser') parts.push(a.laser ? `레이저 점 x ${a.laser.x}, 아래로 ${Math.round(a.laser.y * 100)}%` : '레이저 점 안 보임');
    parts.push(`조향 ${(s.steer || 0) >= 0 ? '+' : ''}${(s.steer || 0).toFixed(2)}` +
               (s.pid ? ` (PID: P ${s.pid.p.toFixed(2)} · I ${s.pid.i.toFixed(2)} · D ${s.pid.d.toFixed(2)})` : ''));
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

  $('depthBtn').disabled = !s.depth_available;
  // 깊이 카메라 (켜져 있을 때만 영상을 받음)
  document.querySelector('input[data-sensor=depth]').disabled = !s.depth_available;
  $('depCard').style.display = s.depth_available ? '' : 'none';
  const depOn = !!s.sensors.depth;
  $('depOff').style.display = depOn ? 'none' : 'flex';
  if (depOn && !$('dep').getAttribute('src')) $('dep').src = '/stream3';
  if (!depOn && $('dep').getAttribute('src')) $('dep').removeAttribute('src');
  $('depInfo').textContent = !s.depth ? '꺼짐' : `${s.depth.fps == null ? '-' : s.depth.fps} fps · 앞 ` +
    (s.depth.too_close ? '너무 가까움 (정지)' : s.depth.front == null ? '-' : s.depth.front + ' cm') +
    (s.depth.stop_use ? ' · 정지에 사용' : '');

  // 먼 거리 웹캠 (켜져 있을 때만 영상을 받음)
  const webSw = document.querySelector('input[data-sensor=webcam]');
  webSw.disabled = !s.webcam_available;
  $('webCard').style.display = s.webcam_available ? '' : 'none';
  $('pidFarOpt').hidden = !s.webcam_available;
  const webOn = !!s.sensors.webcam;
  $('webOff').style.display = webOn ? 'none' : 'flex';
  if (webOn && !$('web').getAttribute('src')) $('web').src = '/stream2';
  if (!webOn && $('web').getAttribute('src')) $('web').removeAttribute('src');
  $('webInfo').textContent = s.webcam ? `${s.webcam.fps == null ? '-' : s.webcam.fps} fps · ${s.webcam.size || '-'}` : '꺼짐';
  const fr = s.far;
  $('farInfo').innerHTML = !webOn ? '' : !fr ? '먼 기준선 <b>안 보임</b>' :
    `먼 기준선 <b>보임</b> · ${fr.range[0]}~${fr.range[1]} m · 곡률 ${fr.curvature >= 0 ? '+' : ''}${fr.curvature} /m ` +
    `(${Math.abs(fr.curvature) < 0.05 ? '직선' : fr.curvature > 0 ? '오른쪽 곡선' : '왼쪽 곡선'}) · 신뢰도 ${fr.confidence}`;

  // 카메라 (v2: RealSense 컬러가 주 카메라)
  if (s.camera_name) {
    $('camTitle').textContent = s.camera_name === 'RealSense' ? '카메라 (RealSense 컬러)' :
      s.camera_name === 'CSI' ? '카메라 (CSI)' : '카메라';
    $('camBox').classList.toggle('main169', s.camera_name !== 'CSI');
  }
  showGps(s);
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


// ------------------------------------------------------------------ 조향 PID 게인
let pidGains = {};
const PID_NAME = {line: '기준선', lidar: 'LiDAR 가운데', laser: '레이저', ai: 'AI', far: '웹캠 먼 기준선', depth: '깊이 주행'};
function showPidInputs() {
  const g = pidGains[$('pidSrc').value];
  if (!g) return;
  $('pidKp').value = g[0]; $('pidKi').value = g[1]; $('pidKd').value = g[2];
}
function loadPid(q) {
  return fetch('/pid' + (q || ''), {cache: 'no-store'}).then(r => r.json()).then(v => { pidGains = v.gains || {}; showPidInputs(); });
}
$('pidSrc').addEventListener('change', showPidInputs);
$('pidApply').addEventListener('click', () => {
  const src = $('pidSrc').value, v = ['pidKp', 'pidKi', 'pidKd'].map(id => parseFloat($(id).value));
  if (v.some(x => !(x >= 0))) { $('pidMsg').textContent = '0 이상 숫자를 넣으세요'; return; }
  loadPid(`?source=${src}&kp=${v[0]}&ki=${v[1]}&kd=${v[2]}`)
    .then(() => { $('pidMsg').textContent = '적용·저장됨'; setTimeout(() => $('pidMsg').textContent = '', 2000); })
    .catch(() => { $('pidMsg').textContent = '실패'; });
});
$('pidbox').addEventListener('toggle', () => { if ($('pidbox').open) loadPid().catch(() => {}); });
function showPid(p) {
  if (!p) { $('pidNow').textContent = '출발하면 P·I·D 값이 여기 보입니다.'; return; }
  const f = v => (v >= 0 ? '+' : '') + v.toFixed(2);
  $('pidNow').textContent = `${PID_NAME[p.source] || p.source}: 오차 ${f(p.err)} → P ${f(p.p)} · I ${f(p.i)} · D ${f(p.d)}` +
    (p.ff ? ` · 기울기 ${f(p.ff)}` : '') + ` = 조향 ${f(p.out)}`;
  if ($('pidbox').open && !$('pidbox').contains(document.activeElement) && $('pidSrc').value !== p.source && pidGains[p.source]) {
    $('pidSrc').value = p.source; showPidInputs();
  }
}

// ------------------------------------------------------------------ 주행 화면 (예상 경로·장애물)
// 좌표: LiDAR 중심 원점, x = 앞(cm), y = 오른쪽(cm). 서버의 scene.py 가 경로와 장애물 상자를 계산합니다.
const LEVEL_COLOR = {stop: '--stop', slow: '--warn', path: '#e8d44d', side: '#8a93a0'};
const levelColor = (lv, c) => { const v = LEVEL_COLOR[lv] || '#8a93a0'; return v.startsWith('--') ? c(v) : v; };
const LEVEL_TEXT = {stop: '정지 거리', slow: '감속 구역', path: '', side: ''};
let camPathOn = store.get('campath', '1') === '1';
$('camPathOn').checked = camPathOn;
$('camPathOn').addEventListener('change', e => { camPathOn = e.target.checked; store.set('campath', camPathOn ? '1' : '0'); drawCamPath(); });

function sizeCanvas(cv, ratio) {
  const dpr = window.devicePixelRatio || 1;
  const w = Math.round(cv.clientWidth * dpr) || 640, h = Math.round(w / ratio);
  if (cv.width !== w || cv.height !== h) { cv.width = w; cv.height = h; }
  return [w, h, dpr];
}
// 차 뒤 위쪽에서 내려다보는 가상 카메라
function chaseProject(W, H, x, y, z) {
  const cx = -130, ch = 135, th = 30 * Math.PI / 180, f = (W / 2) / Math.tan(35 * Math.PI / 180);
  const dx = x - cx, dz = (z || 0) - ch;
  const zc = dx * Math.cos(th) - dz * Math.sin(th);
  const yc = -dx * Math.sin(th) - dz * Math.cos(th);
  if (zc < 5) return null;
  return [W / 2 + f * y / zc, H * 0.30 + f * yc / zc];
}
function pathEdges(sc) {
  const hw = sc.half_width, L = [], R = [];
  for (const [x, y, h] of sc.path) {
    const nx = -Math.sin(h), ny = Math.cos(h);
    L.push([x - nx * hw, y - ny * hw]); R.push([x + nx * hw, y + ny * hw]);
  }
  return [L, R];
}
function polyPath(ctx, pts) {
  let first = true;
  ctx.beginPath();
  for (const p of pts) { if (!p) continue; first ? ctx.moveTo(p[0], p[1]) : ctx.lineTo(p[0], p[1]); first = false; }
  ctx.closePath();
}
function polyLine(ctx, pts) {
  let first = true;
  ctx.beginPath();
  for (const p of pts) { if (!p) continue; first ? ctx.moveTo(p[0], p[1]) : ctx.lineTo(p[0], p[1]); first = false; }
  ctx.stroke();
}
// 경로 띠 + 끝의 화살촉 (proj: 지면 (x,y) -> 화면 [px,py])
function drawPath(ctx, sc, proj, c, dpr) {
  if (!sc || sc.path.length < 2) return;
  const [L, R] = pathEdges(sc);
  const color = sc.parked ? c('--off') : c('--accent');
  const band = L.map(p => proj(p[0], p[1])).concat(R.slice().reverse().map(p => proj(p[0], p[1])));
  ctx.globalAlpha = sc.moving ? 0.45 : 0.28;
  ctx.fillStyle = color; polyPath(ctx, band); ctx.fill();
  ctx.globalAlpha = 0.9; ctx.strokeStyle = color; ctx.lineWidth = 2 * dpr;
  polyLine(ctx, L.map(p => proj(p[0], p[1])));
  polyLine(ctx, R.map(p => proj(p[0], p[1])));
  const [x, y, h] = sc.path[sc.path.length - 1];
  if (sc.clear != null) {               // 경로가 장애물 앞에서 끝나면 가로선
    ctx.globalAlpha = 1; ctx.strokeStyle = levelColor(sc.clear_level, c); ctx.lineWidth = 4 * dpr;
    polyLine(ctx, [proj(L[L.length - 1][0], L[L.length - 1][1]), proj(R[R.length - 1][0], R[R.length - 1][1])]);
  } else {                              // 화살촉: 마지막 점에서 진행 방향으로
    const d = sc.dir, hw = sc.half_width * 1.7, len = 24;
    const fx = Math.cos(h) * d, fy = Math.sin(h) * d, nx = -Math.sin(h), ny = Math.cos(h);
    const tip = proj(x + fx * len, y + fy * len), a = proj(x - nx * hw, y - ny * hw), b = proj(x + nx * hw, y + ny * hw);
    if (tip && a && b) {
      ctx.globalAlpha = sc.moving ? 0.95 : 0.6; ctx.fillStyle = color;
      polyPath(ctx, [a, tip, b]); ctx.fill();
    }
  }
  ctx.globalAlpha = 1;
}
function drawBox(ctx, W, H, x0, x1, y0, y1, z1, fill, stroke, dpr) {
  const P = (x, y, z) => chaseProject(W, H, x, y, z);
  const b = [P(x0, y0, 0), P(x1, y0, 0), P(x1, y1, 0), P(x0, y1, 0)];
  const t = [P(x0, y0, z1), P(x1, y0, z1), P(x1, y1, z1), P(x0, y1, z1)];
  if (b.concat(t).some(p => !p)) return;
  ctx.lineWidth = 1.5 * dpr; ctx.strokeStyle = stroke; ctx.fillStyle = fill;
  const faces = [[b[1], b[2], t[2], t[1]], [b[0], b[1], t[1], t[0]], [b[3], b[2], t[2], t[3]], [b[0], b[3], t[3], t[0]], t];
  for (const f of faces) { polyPath(ctx, f); ctx.globalAlpha = 0.5; ctx.fill(); ctx.globalAlpha = 1; ctx.stroke(); }
}
function draw3d() {
  const cv = $('view3d'), [W, H, dpr] = sizeCanvas(cv, 16 / 9);
  const ctx = cv.getContext('2d'), css = getComputedStyle(document.documentElement);
  const c = n => css.getPropertyValue(n).trim();
  const sc = last && last.scene;
  ctx.clearRect(0, 0, W, H);
  const proj = (x, y) => chaseProject(W, H, x, y, 0);
  // 바닥 격자 50cm
  ctx.strokeStyle = c('--line'); ctx.lineWidth = dpr;
  for (let x = -50; x <= 400; x += 50) polyLine(ctx, [proj(x, -150), proj(x, 150)]);
  for (let y = -150; y <= 150; y += 50) polyLine(ctx, [proj(-50, y), proj(400, y)]);
  if (!sc) { $('viewInfo').textContent = ''; return; }
  // LiDAR 점
  if (lastScan && last.sensors && last.sensors.lidar) {
    ctx.fillStyle = '#a46cf0';
    for (const [a, cm] of lastScan.points) {
      if (cm > 400) continue;
      const t = a * Math.PI / 180, p = proj(cm * Math.cos(t), cm * Math.sin(t));
      if (!p) continue;
      const r = Math.max(1.2, 3.2 - cm / 150) * dpr;
      ctx.beginPath(); ctx.arc(p[0], p[1], r, 0, Math.PI * 2); ctx.fill();
    }
  }
  drawPath(ctx, sc, proj, c, dpr);
  if (sc.far && sc.far.length >= 2) {          // 웹캠이 본 먼 기준선 (초록)
    ctx.strokeStyle = '#3fd07a'; ctx.lineWidth = 3 * dpr; ctx.setLineDash([8 * dpr, 6 * dpr]);
    polyLine(ctx, sc.far.map(p => proj(p[0], p[1])));
    ctx.setLineDash([]);
  }
  // 장애물 상자 (먼 것부터)
  const boxes = sc.obstacles.slice().sort((a, b) => (b.x0 + b.x1) - (a.x0 + a.x1));
  for (const o of boxes) {
    const col = levelColor(o.level, c);
    drawBox(ctx, W, H, o.x0, Math.max(o.x1, o.x0 + 4), o.y0, Math.max(o.y1, o.y0 + 4), o.ultra ? 15 : 22, col, col, dpr);
  }
  // 내 차
  const car = sc.car;
  drawBox(ctx, W, H, car.rear, car.front, -car.half_width, car.half_width, 16, '#dfe3e8', '#ffffff', dpr);
  // 글자
  ctx.font = `600 ${14 * dpr}px system-ui, "Malgun Gothic", sans-serif`;
  let msg, col;
  const side = sc.dir > 0 ? '전방' : '후방';
  if (sc.parked) { msg = 'P 주차 — 움직이지 않음'; col = c('--dim'); }
  else if (sc.clear != null) {
    msg = `${side} 경로 위 장애물 ${sc.clear} cm` + (LEVEL_TEXT[sc.clear_level] ? ` — ${LEVEL_TEXT[sc.clear_level]}` : '');
    col = levelColor(sc.clear_level, c);
  } else { msg = `${side} 경로 비어 있음`; col = c('--ok'); }
  ctx.fillStyle = col; ctx.fillText(msg, 10 * dpr, 22 * dpr);
  $('viewInfo').textContent = `조향 ${(last.steer || 0) >= 0 ? '+' : ''}${(last.steer || 0).toFixed(2)} · ${sc.dir > 0 ? '전진' : '후진'} · 물체 ${sc.obstacles.length}개`;
}
// 카메라 영상 위 경로 (scene.cam: 영상 좌표 0~1 의 좌·우 가장자리, 전진일 때만)
function drawCamPath() {
  const cv = $('camPath'), [W, H, dpr] = sizeCanvas(cv, cv.clientWidth / Math.max(1, cv.clientHeight) || 1);
  const ctx = cv.getContext('2d'), css = getComputedStyle(document.documentElement);
  const c = n => css.getPropertyValue(n).trim();
  ctx.clearRect(0, 0, W, H);
  const sc = last && last.scene;
  if (!camPathOn || !sc || !sc.cam || !last.sensors || !last.sensors.camera) return;
  const L = sc.cam.left.map(p => [p[0] * W, p[1] * H]), R = sc.cam.right.map(p => [p[0] * W, p[1] * H]);
  const color = sc.parked ? c('--off') : c('--accent');
  ctx.globalAlpha = sc.moving ? 0.35 : 0.22; ctx.fillStyle = color;
  polyPath(ctx, L.concat(R.slice().reverse())); ctx.fill();
  ctx.globalAlpha = 0.9; ctx.strokeStyle = color; ctx.lineWidth = 2.5 * dpr;
  polyLine(ctx, L); polyLine(ctx, R);
  const a = L[L.length - 1], b = R[R.length - 1];
  if (sc.clear != null) {
    ctx.globalAlpha = 1; ctx.strokeStyle = levelColor(sc.clear_level, c); ctx.lineWidth = 4 * dpr;
    polyLine(ctx, [a, b]);
  } else {                              // 화살촉
    const pa = L[L.length - 2], pb = R[R.length - 2];
    const mx = (a[0] + b[0]) / 2, my = (a[1] + b[1]) / 2, px = (pa[0] + pb[0]) / 2, py = (pa[1] + pb[1]) / 2;
    const w = Math.hypot(b[0] - a[0], b[1] - a[1]), n = Math.hypot(mx - px, my - py) || 1;
    const ux = (mx - px) / n, uy = (my - py) / n;
    ctx.globalAlpha = sc.moving ? 0.95 : 0.6; ctx.fillStyle = color;
    polyPath(ctx, [[mx - uy * w * 0.85, my + ux * w * 0.85], [mx + ux * w * 1.1, my + uy * w * 1.1],
                   [mx + uy * w * 0.85, my - ux * w * 0.85]]);
    ctx.fill();
  }
  ctx.globalAlpha = 1;
}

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
  const sc = last && last.scene;
  if (sc) {
    drawPath(ctx, sc, (x, y) => [mid + y * k, mid - x * k], c, dpr);
    ctx.lineWidth = 2 * dpr;
    for (const o of sc.obstacles) {
      ctx.strokeStyle = levelColor(o.level, c);
      ctx.strokeRect(mid + o.y0 * k - 2 * dpr, mid - o.x1 * k - 2 * dpr, (o.y1 - o.y0) * k + 4 * dpr, (o.x1 - o.x0) * k + 4 * dpr);
    }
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
// ------------------------------------------------------------------ GPS
// 지도: 휴대폰이 인터넷(모바일 데이터)에 연결돼 있으면 OpenStreetMap 지도 위에, 아니면 궤적만 그림
let gpsInflight = false, gpsLast = null, gpsMap = null, gpsMarker = null, gpsLine = null, leafletState = 'none';
function loadLeaflet() {
  if (leafletState !== 'none') return;
  leafletState = 'loading';
  const css = document.createElement('link');
  css.rel = 'stylesheet'; css.href = 'https://unpkg.com/leaflet@1.9.4/dist/leaflet.css';
  document.head.appendChild(css);
  const js = document.createElement('script');
  js.src = 'https://unpkg.com/leaflet@1.9.4/dist/leaflet.js';
  js.onload = () => { leafletState = 'ready'; drawGps(); };
  js.onerror = () => { leafletState = 'failed'; drawGps(); };
  document.head.appendChild(js);
  setTimeout(() => { if (leafletState === 'loading') { leafletState = 'failed'; drawGps(); } }, 8000);
}
function gpsFixText(g) {
  if (!g) return '꺼짐';
  if (g.error && !g.ok) return g.error;
  if (!g.ok) return g.fix > 0 ? '수신 끊김' : '위성 찾는 중…';
  return ({1: 'GPS', 2: 'DGPS', 4: 'RTK', 5: 'RTK float'}[g.fix] || 'fix ' + g.fix) + ' 수신';
}
function showGps(s) {
  const sw = document.querySelector('input[data-sensor=gps]');
  sw.disabled = !s.gps_available;
  $('gpsCard').style.display = s.gps_available ? '' : 'none';
  if (!s.gps_available) return;
  const g = s.gps;
  $('gpsInfo').textContent = gpsFixText(g);
  $('gpsInfo').style.color = g && g.ok ? 'var(--ok)' : 'var(--dim)';
  const f = (v, n) => v == null ? '-' : Number(v).toFixed(n);
  $('gpsLat').textContent = g && g.lat != null ? f(g.lat, 6) : '-';
  $('gpsLon').textContent = g && g.lon != null ? f(g.lon, 6) : '-';
  $('gpsSpd').textContent = g ? f(g.speed_kmh, 1) : '-';
  $('gpsCrs').textContent = g && g.course != null && (g.speed_kmh || 0) > 1 ? Math.round(g.course) + '°' : '-';
  $('gpsSat').textContent = g ? `${fmt(g.sats)} / ${fmt(g.sats_view)}` : '-';
  $('gpsHdop').textContent = g ? fmt(g.hdop) : '-';
  $('gpsAlt').textContent = g ? f(g.alt, 1) : '-';
  const link = $('gpsLink');
  if (g && g.ok) {
    link.hidden = false;
    link.href = `https://www.openstreetmap.org/?mlat=${g.lat}&mlon=${g.lon}#map=19/${g.lat}/${g.lon}`;
  } else link.hidden = true;
  $('gpsNote').textContent = g && g.ok && g.hdop != null && g.hdop > 3 ? '정밀도 낮음 (하늘이 트인 곳에서 더 정확)' : '';
}
function pollGps() {
  if (gpsInflight || !last || !last.gps_available || !last.sensors || !last.sensors.gps || document.hidden) return;
  gpsInflight = true;
  fetch('/gps', {cache: 'no-store'}).then(r => r.json()).then(v => {
    gpsLast = v;
    $('gpsTrk').textContent = v.track ? v.track.length : '-';
    if (v.fix && v.fix.ok) loadLeaflet();
    drawGps();
  }).catch(() => {}).finally(() => { gpsInflight = false; });
}
function drawGps() {
  const v = gpsLast, g = v && v.fix;
  const pts = (v && v.track) ? v.track.slice() : [];
  if (g && g.ok) pts.push([g.lat, g.lon]);
  if (leafletState === 'ready' && window.L) {
    $('gpsCanvas').style.display = 'none';
    if (!gpsMap) {
      gpsMap = L.map('gpsMap', {zoomControl: true, attributionControl: true});
      L.tileLayer('https://tile.openstreetmap.org/{z}/{x}/{y}.png',
        {maxZoom: 19, attribution: '&copy; OpenStreetMap contributors'}).addTo(gpsMap);
      gpsLine = L.polyline([], {color: '#4c8bf5', weight: 4}).addTo(gpsMap);
      gpsMarker = L.circleMarker([0, 0], {radius: 7, color: '#fff', weight: 2, fillColor: '#4c8bf5', fillOpacity: 1}).addTo(gpsMap);
      if (g && g.ok) gpsMap.setView([g.lat, g.lon], 18);
    }
    gpsLine.setLatLngs(pts);
    if (g && g.ok) {
      gpsMarker.setLatLng([g.lat, g.lon]);
      if ($('gpsFollow').checked) gpsMap.panTo([g.lat, g.lon], {animate: false});
    }
    return;
  }
  // 지도 없이: 출발점 기준 미터 좌표로 궤적만
  const cv = $('gpsCanvas'), [W, H, dpr] = sizeCanvas(cv, cv.clientWidth / Math.max(1, cv.clientHeight));
  const ctx = cv.getContext('2d'), css = getComputedStyle(document.documentElement);
  const c = n => css.getPropertyValue(n).trim();
  ctx.clearRect(0, 0, W, H);
  ctx.fillStyle = c('--dim'); ctx.font = `${12 * dpr}px sans-serif`;
  if (!pts.length) {
    ctx.fillText(!last || !last.sensors || !last.sensors.gps ? 'GPS 꺼짐' : gpsFixText(g), 10 * dpr, 20 * dpr);
    return;
  }
  const lat0 = pts[pts.length - 1][0], lon0 = pts[pts.length - 1][1];
  const kx = 111320 * Math.cos(lat0 * Math.PI / 180), ky = 110540;
  const xy = pts.map(p => [(p[1] - lon0) * kx, (p[0] - lat0) * ky]);
  let span = 20;
  for (const [x, y] of xy) span = Math.max(span, Math.abs(x) * 2.2, Math.abs(y) * 2.2);
  const k = Math.min(W, H) / span;
  const P = ([x, y]) => [W / 2 + x * k, H / 2 - y * k];
  ctx.strokeStyle = c('--accent'); ctx.lineWidth = 3 * dpr; ctx.beginPath();
  xy.forEach((p, i) => { const [a, b] = P(p); i ? ctx.lineTo(a, b) : ctx.moveTo(a, b); });
  ctx.stroke();
  const [cx, cy] = P(xy[xy.length - 1]);
  ctx.fillStyle = c('--accent'); ctx.beginPath(); ctx.arc(cx, cy, 6 * dpr, 0, 7); ctx.fill();
  ctx.strokeStyle = '#fff'; ctx.lineWidth = 2 * dpr; ctx.stroke();
  // 축척 막대
  const nice = [1, 2, 5, 10, 20, 50, 100, 200, 500, 1000].find(m => m * k > 60 * dpr) || 1000;
  ctx.strokeStyle = c('--dim'); ctx.lineWidth = 2 * dpr; ctx.beginPath();
  ctx.moveTo(10 * dpr, H - 12 * dpr); ctx.lineTo(10 * dpr + nice * k, H - 12 * dpr); ctx.stroke();
  ctx.fillText(nice + ' m', 10 * dpr, H - 18 * dpr);
  ctx.fillText('N ↑', W - 34 * dpr, 18 * dpr);
  if (leafletState === 'failed') ctx.fillText('지도 없음 (인터넷 연결 안 됨) — 궤적만 표시', 10 * dpr, 18 * dpr);
}
$('gpsClear').addEventListener('click', () => {
  fetch('/gps?clear=1', {cache: 'no-store'}).then(r => r.json()).then(v => { gpsLast = v; drawGps(); }).catch(() => {});
});
setInterval(pollGps, 1000);

drawRadar(null, 'LiDAR 꺼짐');
addEventListener('resize', () => { drawRadar(lastScan); draw3d(); drawCamPath(); drawGps(); if (gpsMap) gpsMap.invalidateSize(); });
setInterval(tick, 100);
setInterval(pollLidar, 250);
</script>
</body></html>
"""
