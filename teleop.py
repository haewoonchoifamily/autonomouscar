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
  LiDAR 켜고 시작   : python3 teleop.py --lidar     (카메라·초음파·LiDAR 는 화면 스위치로도 켜고 끔)
  블루투스도 받기   : python3 teleop.py --bluetooth (PC 에서 python bt_remote.py <AutoCar BT 주소>)
  PC 시뮬레이션    : python teleop.py --sim       (브라우저: http://127.0.0.1:8080)
                     ('localhost' 는 Windows 에서 IPv6 를 먼저 시도해 요청마다 2초씩 늦어짐)

표준 라이브러리만 사용하므로 추가 설치가 필요 없습니다 (Jetson Python 3.6 호환).
"""
import argparse
import json
import os
import socket
import subprocess
import sys
import threading
import time

import cv2
import numpy as np

from ai_drive import AiSteer, track_model_spec
from depth_nav import DepthNav
from far_view import FarLine
from assist import LaserDetector, LineFollower, center_error, draw_overlay
from config import Config, use_csi_camera
from controller import PID, clip
from obstacle import LidarMonitor
from scene import Scene
from teleop_web import Server, make_handler

DEADMAN_SEC = 0.5           # 이 시간 동안 명령이 없으면 정지
OWNER_SEC = 1.0             # 조종 기기가 이 시간 동안 명령이 없으면 조종권 해제
OWNER_IDLE_SEC = 2.0        # 조종 기기가 이 시간 동안 멈춰 있으면 다른 기기가 운전을 시작할 수 있음
CONTROL_HZ = 20
JPEG_QUALITY = 70
BT_JPEG_QUALITY = 45        # 블루투스는 대역폭이 작아 화질을 낮춤
BT_CHANNEL = 22             # RFCOMM 채널 (bt_remote.py 와 같아야 함, 낮은 번호는 헤드셋 등 시스템 서비스가 씀)


def _gps_brief(g):
    """상태 JSON 용으로 GPS 값을 짧게 반올림"""
    if not g:
        return None
    rr = lambda v, n: None if v is None else round(v, n)
    return {'ok': g.get('ok', False), 'fix': g.get('fix'), 'lat': rr(g.get('lat'), 7), 'lon': rr(g.get('lon'), 7),
            'alt': rr(g.get('alt'), 1), 'sats': g.get('sats'), 'sats_view': g.get('sats_view'),
            'hdop': rr(g.get('hdop'), 1), 'speed_kmh': rr(g.get('speed_kmh'), 1), 'course': rr(g.get('course'), 0),
            'utc': g.get('utc'), 'age': rr(g.get('age'), 1), 'port': g.get('port'), 'error': g.get('error')}


class Teleop(object):
    """하드웨어는 이 클래스의 제어 스레드에서만 다룹니다 (HTTP 스레드는 명령만 전달)."""

    SENSORS = ('camera', 'ultrasonic', 'lidar', 'webcam', 'depth', 'gps')
    # manual : 키보드/버튼으로 직접 운전
    # auto   : 가운데 기준선이 보이면 따라가고, 안 보이면 LiDAR 로 통로 가운데를 유지
    # laser  : 532nm 레이저 점이 가리키는 곳까지 가서 멈춤
    # ai     : 학습한 트랙 모델(Track_Model.h5)이 영상에서 조향을 예측 (일반 '자동 주행' 은 규칙 기반 OpenCV)
    # depth  : 초음파·카메라·LiDAR 를 끄고 깊이 카메라(RealSense)만으로 장애물을 피해 주행
    MODES = ('manual', 'auto', 'laser', 'ai', 'depth')
    DEPTH_MODE_OFF = ('camera', 'ultrasonic', 'lidar')    # 깊이 주행에서 끄는 센서

    def __init__(self, hw, cfg, max_speed, lidar_on=False, ai=None):
        self.hw = hw
        self.cfg = cfg
        self.max_speed = max_speed
        self.lidar = None
        if hw.has_lidar():          # 연결돼 있으면 모니터는 늘 만들어 두고, 켜고 끄기만 함
            self.lidar = LidarMonitor(hw, cfg, enabled=lidar_on)
            self.lidar.start()
        # 화면의 스위치로 켜고 끄는 센서
        self._sensors = {'camera': True, 'ultrasonic': True, 'lidar': self.lidar is not None and lidar_on,
                         'webcam': hw.has_webcam(), 'depth': hw.has_depthcam(), 'gps': hw.has_gps()}
        self._cam_fps = None
        self._t_frame = None
        self._cam_size = None
        # 먼 거리 웹캠
        self.far = FarLine(cfg)
        self._web_id = -1
        self._web_frame = None          # 분석 결과를 그린 최신 웹캠 영상
        self._web_fid = 0
        self._web_jpg = (-1, None)
        self._web_fps = None
        self._web_t = None
        self._web_size = None
        # 깊이 카메라 (RealSense)
        self._dep_id = -1
        self._dep_frame = None          # 컬러 | 깊이 색 그림을 나란히 붙인 영상
        self._dep_fid = 0
        self._dep_jpg = (-1, None)
        self._dep_fps = None
        self._dep_t = None
        self._dep_front = None          # 앞 가운데 영역의 가까운 거리 (cm)
        self._dep_view_t = 0.0          # 누군가 깊이 영상을 마지막으로 본 시각 (안 보면 그림을 만들지 않음)
        self.dnav = DepthNav(cfg)
        self._dnav = None               # 최근 깊이 주행 결과
        self._dnav_t = 0.0
        self._saved_sensors = None      # 깊이 주행에 들어가기 전 센서 상태 (나올 때 되돌림)
        self._dep_front_t = 0.0         # 앞 거리를 마지막으로 잰 시각
        self._dep_close_t = None        # 가까운 물체가 측정 불가로 바뀐 시각 (너무 가까움으로 판단 중)
        self._dep_last_valid = None     # 마지막으로 잰 유효한 앞 거리 (cm)
        self._far = None                # 최근 먼 기준선 결과 (status 용)
        self._far_t = 0.0

        self._lock = threading.Lock()
        self._speed = 0             # 요청 속도 -max~max (음수=후진)
        self._steer = 0.0           # 요청 조향 -1(좌)~1(우)
        self._override = False      # True 면 장애물 정지 해제
        self._mode = 'manual'
        self._overlay = False       # 수동 모드에서도 영상 분석 결과를 그릴지
        self._last_cmd = 0.0
        self.line = LineFollower(cfg)
        self.laser = LaserDetector(cfg)
        self.ai = ai if ai is not None else AiSteer(cfg, None, 'Track_Model.h5')
        self.scene = Scene(cfg)
        # 보조 주행 조향 PID (오차의 출처마다 하나씩)
        gains = dict((k, list(v)) for k, v in cfg.PID_GAINS.items())
        gains.update(load_pid_gains())
        self.pids = dict((k, PID(*gains[k], out_limit=(cfg.CENTER_STEER_MAX if k == 'lidar' else 1.0),
                                 i_limit=cfg.PID_I_LIMIT, d_alpha=cfg.PID_D_ALPHA)) for k in cfg.PID_GAINS)
        self._pid_src = None
        self._pid_info = None
        self._scene = None
        self._dir = 1               # 마지막으로 움직인 방향 (멈춰 있을 때 경로를 이쪽으로 그림)
        self._n_step = 0
        self._go_prev = False
        self._auto_steer = 0.0
        self._loop_ms = None
        self._gear = 'P'            # 켜질 때는 항상 주차. D 로 바꿔야 움직임
        self.sim = False
        self.https_port = None
        # 조종권: 여러 기기가 화면을 열어도 한 기기만 운전. 정지는 누구나 가능
        self._owner = None          # 조종 중인 기기 id
        self._owner_seen = 0.0      # 그 기기의 마지막 명령 시각
        self._owner_active = 0.0    # 그 기기가 마지막으로 '움직이라는' 명령을 보낸 시각
        self._jpeg = None
        self._jpeg_id = 0
        self._frame = None
        self._small = (-1, None)    # 블루투스용 저화질 JPEG 캐시 (frame_id, bytes)
        self._status = {}
        self._running = True
        self._battery = None
        self._t_aux = 0.0
        self._thread = threading.Thread(target=self._loop)
        self._thread.daemon = True

    # ---------------------------------------------------------------- HTTP 스레드에서 호출
    def command(self, speed, steer, override, mode='manual', overlay=False, client=None, stop=False):
        """
        mode 가 auto/laser 이면 speed > 0 은 '출발' 뜻이고, 조향은 차가 정합니다.
        반환값: 이 기기가 조종권을 가졌으면 True, 다른 기기가 운전 중이라 무시했으면 False.
          - 조종 중인 기기가 OWNER_SEC 동안 조용하면(창 닫힘) 아무 기기나 조종권을 얻음
          - 조종 중인 기기가 OWNER_IDLE_SEC 동안 움직이지 않으면, 움직이는 명령을 보낸 기기가 가져감
          - stop=True (정지 버튼) 는 누가 보내든 바로 멈추고 조종권도 가져감
        """
        now = time.time()
        client = client or 'default'
        active = speed != 0 or abs(steer) > 0.01
        with self._lock:
            owner_here = self._owner is not None and now - self._owner_seen < OWNER_SEC
            if stop:
                speed, steer, active = 0, 0.0, False
            elif owner_here and client != self._owner:
                if not (active and now - self._owner_active > OWNER_IDLE_SEC):
                    return False                # 보기 전용
            if client != self._owner:
                print('[teleop] 조종 기기 변경: %s' % client)
            self._owner, self._owner_seen = client, now
            if active:
                self._owner_active = now
            self._speed = int(clip(speed, -self.max_speed, self.max_speed))
            self._steer = clip(steer, -1.0, 1.0)
            self._override = override
            prev_mode = self._mode
            self._mode = mode if mode in self.MODES else 'manual'
            self._overlay = bool(overlay)
            self._last_cmd = now
            new_mode = self._mode
        if new_mode == 'ai':
            self.ai.request()                   # 처음이면 모델을 백그라운드에서 불러오기 시작
        if new_mode != prev_mode and 'depth' in (new_mode, prev_mode):
            self._switch_depth_mode(new_mode == 'depth')
        return True

    def _switch_depth_mode(self, entering):
        """깊이 주행: 들어갈 때 초음파·카메라·LiDAR 를 끄고 깊이 카메라를 켬, 나올 때 원래대로."""
        if entering:
            with self._lock:
                self._saved_sensors = dict((k, self._sensors[k]) for k in self.DEPTH_MODE_OFF)
            changes = dict((k, False) for k in self.DEPTH_MODE_OFF)
            changes['depth'] = True
            self.dnav.theta = 0.0
            print('[teleop] 깊이 주행: 초음파·카메라·LiDAR 끔, 깊이 카메라만 사용')
        else:
            changes = self._saved_sensors or {}
            self._saved_sensors = None
            print('[teleop] 깊이 주행 끝: 센서 원래대로')
        self.set_sensors(changes)

    def jpeg(self):
        with self._lock:
            return self._jpeg_id, self._jpeg

    def depth_jpeg(self):
        """깊이 카메라 영상 JPEG (보는 사람이 있을 때만, 같은 프레임은 한 번만 인코딩)."""
        self._dep_view_t = time.time()
        with self._lock:
            fid, frame, cached = self._dep_fid, self._dep_frame, self._dep_jpg
        if frame is None:
            return fid, None
        if cached[0] != fid:
            ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
            cached = (fid, buf.tobytes() if ok else None)
            with self._lock:
                self._dep_jpg = cached
        return cached

    def webcam_jpeg(self):
        """웹캠 영상 JPEG (보는 사람이 있을 때만, 같은 프레임은 한 번만 인코딩)."""
        with self._lock:
            fid, frame, cached = self._web_fid, self._web_frame, self._web_jpg
        if frame is None:
            return fid, None
        if cached[0] != fid:
            ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
            cached = (fid, buf.tobytes() if ok else None)
            with self._lock:
                self._web_jpg = cached
        return cached

    def small_jpeg(self):
        """블루투스로 보낼 저화질 JPEG (같은 프레임은 한 번만 인코딩)."""
        with self._lock:
            fid, frame, cached = self._jpeg_id, self._frame, self._small
        if frame is None:
            return fid, None
        if cached[0] != fid:
            ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, BT_JPEG_QUALITY])
            cached = (fid, buf.tobytes() if ok else None)
            with self._lock:
                self._small = cached
        return cached

    def status(self):
        with self._lock:
            return dict(self._status)

    def set_pid(self, source, kp, ki, kd):
        """웹 화면에서 PID 게인 변경 (다음 제어 주기부터 적용, pid_gains.json 에 저장)."""
        if source not in self.pids:
            return False
        vals = [float(clip(v, 0.0, 10.0)) for v in (kp, ki, kd)]
        with self._lock:
            self.pids[source].set_gains(*vals)
            self.pids[source].reset()
            gains = dict((k, p.gains()) for k, p in self.pids.items())
        save_pid_gains(gains)
        print('[teleop] PID %s = Kp %.3f Ki %.3f Kd %.3f' % (source, vals[0], vals[1], vals[2]))
        return True

    def pid_gains(self):
        with self._lock:
            return dict((k, p.gains()) for k, p in self.pids.items())

    def set_gear(self, gear, client=None):
        """P: 주차 (모든 주행 명령 무시), D: 주행. P 는 누구나, 언제든 걸 수 있음."""
        gear = 'D' if gear == 'D' else 'P'
        with self._lock:
            if gear != self._gear:
                print('[teleop] 기어 %s (%s)' % (gear, client or '-'))
            self._gear = gear
            self._speed, self._steer = 0, 0.0
            if self._status:
                self._status['gear'] = gear
        # 실제 정지는 다음 제어 주기(50ms 이내)에 제어 스레드가 함 (하드웨어는 그 스레드만 다룸)

    def shutdown(self):
        """AutoCar 를 주차로 바꾸고 Jetson 전원을 끕니다. 반환: (성공, 메시지)"""
        self.set_gear('P')
        if self.sim:
            return False, '시뮬레이션에서는 PC 를 끄지 않습니다.'
        cmds = [['systemctl', '--no-ask-password', 'poweroff'],
                ['sudo', '-n', '/sbin/shutdown', '-h', 'now']]
        errors = []
        for cmd in cmds:
            try:
                p = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=10)
            except (OSError, subprocess.SubprocessError) as e:
                errors.append(str(e))
                continue
            if p.returncode == 0:
                print('[teleop] 시스템 종료: %s' % ' '.join(cmd))
                return True, 'AutoCar 를 끄는 중입니다. 화면이 꺼지고 팬이 멈추면 전원 스위치를 내려도 됩니다.'
            errors.append(p.stdout.decode('utf-8', 'replace').strip()[:120])
        print('[teleop] 시스템 종료 실패: %s' % ' / '.join(errors))
        return False, ('종료 권한이 없습니다. AutoCar 터미널에서 한 번만 실행하세요: '
                       'echo "soda ALL=(root) NOPASSWD: /sbin/shutdown" | sudo tee /etc/sudoers.d/autocar-shutdown')

    def set_sensors(self, changes):
        """{'camera': bool, 'ultrasonic': bool, 'lidar': bool} 중 바꿀 것만."""
        with self._lock:
            for name, on in changes.items():
                if name not in self.SENSORS:
                    continue
                if name == 'lidar':
                    if self.lidar is None:
                        on = False              # 연결 안 된 LiDAR 는 켤 수 없음
                    else:
                        self.lidar.set_enabled(on)
                if name == 'camera':
                    self.hw.camera_enable(on)       # RealSense 컬러면 영상 스트림도 멈춤
                    if not on:
                        self._jpeg, self._frame = None, None
                        self._cam_fps = self._t_frame = None
                if name == 'gps':
                    if not self.hw.has_gps():
                        on = False
                    self.hw.gps_enable(on)
                if name == 'depth':
                    if not self.hw.has_depthcam():
                        on = False
                    self.hw.depthcam_enable(on)
                    if not on:
                        self._dep_frame, self._dep_front, self._dep_fps, self._dep_t = None, None, None, None
                if name == 'webcam':
                    if not self.hw.has_webcam():
                        on = False
                    self.hw.webcam_enable(on)
                    if not on:
                        self._web_frame, self._far, self._web_fps, self._web_t = None, None, None, None
                        self.far._lost()
                self._sensors[name] = bool(on)
                print('[teleop] %s %s' % (name, '켬' if on else '끔'))
            if self._status:            # 다음 제어 주기 전에도 응답에 바뀐 값이 보이도록
                s = self._sensors
                self._status['sensors'] = dict(s)
                self._status['guard'] = {'front': s['ultrasonic'] or s['lidar'] or (s['depth'] and self.cfg.DEPTH_STOP_USE),
                                         'rear': s['ultrasonic'] or s['lidar']}

    def gps_view(self):
        """GPS 화면용: 최신 위치 + 지나온 궤적 [(위도, 경도)]"""
        if not self.hw.has_gps():
            return {'available': False, 'on': False, 'fix': None, 'track': []}
        return {'available': True, 'on': self._sensors.get('gps', False),
                'fix': _gps_brief(self.hw.gps_fix()), 'track': self.hw.gps_track()}

    def gps_clear(self):
        self.hw.gps_clear()

    def lidar_view(self):
        """LiDAR 화면용: 점 [(각도°, cm)], 섹터 거리, 초당 스캔 수"""
        if self.lidar is None or not self.lidar.enabled:
            return {'on': False, 'available': self.lidar is not None, 'points': []}
        points, hz = self.lidar.view()
        s = self.lidar.snapshot()
        r = lambda v: None if v is None else int(round(v))
        return {'on': True, 'available': True, 'points': points,
                'hz': None if hz is None else round(hz, 1),
                'front': r(s.front) if s else None, 'left': r(s.left) if s else None,
                'right': r(s.right) if s else None, 'offset_cm': self.cfg.LIDAR_OFFSET_CM}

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
            ms = (time.time() - t0) * 1000.0
            self._loop_ms = ms if self._loop_ms is None else 0.9 * self._loop_ms + 0.1 * ms
            time.sleep(max(0.0, period - (time.time() - t0)))
        self.hw.stop()

    def _depth_step(self, now, dep_on, mode='manual'):
        """새 깊이 프레임이 있으면 앞 거리를 재고, 컬러와 깊이 색 그림을 나란히 붙인 표시 영상을 만듦.
        깊이 주행 모드면 장애물 회피 방향도 계산."""
        if not dep_on:
            self._dnav = None
            return
        did, color, depth = self.hw.depthcam_frame()
        if depth is None or did == self._dep_id:
            return
        c = self.cfg
        self._dep_id = did
        if self._dep_t is not None:
            fps = 1.0 / max(1e-3, now - self._dep_t)
            self._dep_fps = fps if self._dep_fps is None else 0.9 * self._dep_fps + 0.1 * fps
        self._dep_t = now
        H, W = depth.shape
        r0, r1 = int(c.DEPTH_FRONT_ROWS[0] * H), int(c.DEPTH_FRONT_ROWS[1] * H)
        c0, c1 = int(c.DEPTH_FRONT_COLS[0] * W), int(c.DEPTH_FRONT_COLS[1] * W)
        roi = depth[r0:r1, c0:c1]
        v = roi[(roi > 0) & (roi < 65535)]
        # 잡음에 흔들리지 않게 가까운 쪽 5% 값을 앞 거리로
        measured = None if v.size < 50 else float(np.percentile(v, 5)) / 10.0
        if measured is not None:
            self._dep_front, self._dep_last_valid, self._dep_close_t = measured, measured, None
        else:
            # 측정 불가: 방금까지 가까이 있었으면 '너무 가까움' (최소 측정 거리 안으로 들어옴)
            if self._dep_last_valid is not None and self._dep_last_valid < c.DEPTH_CLOSE_CM and self._dep_close_t is None:
                self._dep_close_t = now
            self._dep_front = None
        self._dep_front_t = now
        if mode == 'depth':
            self._dnav, self._dnav_t = self.dnav.process(depth), now
        else:
            self._dnav = None
        if now - self._dep_view_t > 2.0:        # 보는 사람이 없으면 거리만 재고 그림은 생략 (CPU 절약)
            return
        vis = cv2.applyColorMap(cv2.convertScaleAbs(depth, alpha=255.0 / c.DEPTH_MAX_MM), cv2.COLORMAP_JET)
        vis[(depth == 0) | (depth == 65535)] = 0
        cv2.rectangle(vis, (c0, r0), (c1, r1), (255, 255, 255), 1)
        if mode == 'depth' and self._dnav is not None:
            self.dnav.draw(vis)
        txt = 'front %s' % ('-' if self._dep_front is None else '%d cm' % self._dep_front)
        cv2.putText(vis, txt, (6, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(vis, txt, (6, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
        if color is not None and color.shape[:2] == depth.shape[:2]:
            shown = np.hstack([color, vis])
        else:
            shown = vis
        with self._lock:
            self._dep_frame = shown
            self._dep_fid += 1

    def _depth_stop_front(self, now):
        """정지·감속에 쓸 깊이 카메라 앞 거리 (cm) 또는 None. 너무 가까워 못 재면 정지 거리 안으로 봄."""
        c = self.cfg
        if not c.DEPTH_STOP_USE or now - self._dep_front_t > c.DEPTH_STALE_SEC:
            return None
        if self._dep_close_t is not None:
            return max(0.0, c.STOP_DIST - 1.0)
        return self._dep_front

    def _far_step(self, now, web_on, mode):
        """새 웹캠 프레임이 있으면 먼 기준선을 찾고 표시용 영상을 만듦. 결과(dict) 또는 None."""
        if not web_on:
            return None
        wid, img = self.hw.webcam_frame()
        if img is None:
            return None
        if wid != self._web_id:
            self._web_id = wid
            if self._web_t is not None:
                fps = 1.0 / max(1e-3, now - self._web_t)
                self._web_fps = fps if self._web_fps is None else 0.9 * self._web_fps + 0.1 * fps
            self._web_t = now
            self._web_size = '%dx%d' % (img.shape[1], img.shape[0])
            r = self.far.process(img)
            if r is not None:
                self._far, self._far_t = r, now
                text = 'FAR line  k=%+.2f  ahead %.1f-%.1fm' % (r['curvature'], r['range'][0], r['range'][1])
            else:
                text = 'FAR line: not found'
            shown = self.far.draw(img, text)
            with self._lock:
                self._web_frame = shown
                self._web_fid += 1
        if self._far is not None and now - self._far_t > 0.5:  # 오래된 결과는 쓰지 않음
            self._far = None
        return self._far

    def _step(self, now):
        cfg = self.cfg
        with self._lock:
            speed, steer, override = self._speed, self._steer, self._override
            mode, overlay = self._mode, self._overlay
            alive = now - self._last_cmd < DEADMAN_SEC
            on = dict(self._sensors)
            gear = self._gear
        if gear != 'D':                         # 주차: 어떤 입력(키·기울기·자동·블루투스)도 무시
            speed, steer, alive = 0, 0.0, False

        # ------------------------------------------------------------ 센서 읽기
        frame = self.hw.frame() if on['camera'] else None
        us_front, us_rear = self.hw.ultrasonic() if on['ultrasonic'] else (None, None)
        lidar_on = self.lidar is not None and on['lidar']
        sectors = self.lidar.snapshot() if lidar_on else None
        points = self.lidar.view()[0] if (lidar_on and sectors is not None) else []
        ld_front = sectors.front if sectors is not None else None
        ld_rear = sectors.rear if sectors is not None else None
        front = _min(us_front, ld_front)        # 정지 판단: 초음파·LiDAR 중 가까운 값
        rear = _min(us_rear, ld_rear)
        if frame is not None:
            if self._t_frame is not None:
                fps = 1.0 / max(1e-3, now - self._t_frame)
                self._cam_fps = fps if self._cam_fps is None else 0.9 * self._cam_fps + 0.1 * fps
            self._t_frame = now
            self._cam_size = '%dx%d' % (frame.shape[1], frame.shape[0])

        if now - self._t_aux > cfg.AUX_SENSOR_PERIOD:
            self._t_aux = now
            self._battery = self.hw.battery()

        # ------------------------------------------------------------ 영상 분석 (실시간)
        line = laser = None
        if frame is not None and (mode == 'auto' or overlay):
            line = self.line.process(frame)
        if frame is not None and (mode == 'laser' or overlay):
            laser = self.laser.process(frame, now)
        if frame is not None and mode == 'ai':
            self.ai.submit(frame)               # 추론은 별도 스레드 (이 루프를 늦추지 않음)
        far = self._far_step(now, on['webcam'], mode)
        self._depth_step(now, on['depth'], mode)
        dep_front = self._depth_stop_front(now) if on['depth'] else None
        front = _min(front, dep_front)          # 정지 판단: 초음파·LiDAR·깊이 카메라 중 가까운 값

        # ------------------------------------------------------------ 보조 주행
        go = mode != 'manual' and speed > 0 and alive
        if go and not self._go_prev:            # '출발' 을 누른 순간: 새 목표로 시작
            self.laser.reset()
            laser = None
            self._auto_steer = steer = 0.0
            for p in self.pids.values():
                p.reset()
            self._pid_src = None
        self._go_prev = go
        source, state, side = 'manual', '', (None, None)
        if mode != 'manual':
            err = ff = None                     # PID 오차와 앞먹임(기준선 기울기)
            if mode == 'auto':
                c_err, l_wall, r_wall = center_error(points, cfg) if points else (None, None, None)
                side = (l_wall, r_wall)
                if line is not None and self.line.found():
                    r_line = self.line.result
                    err, ff = r_line.offset, cfg.K_HEADING * r_line.heading
                    source, state = 'line', '기준선 따라가는 중'
                    if far is not None and cfg.K_FAR_FF:   # 앞으로 올 곡선 방향을 미리 조금 더함 (기본 끔)
                        ff += cfg.K_FAR_FF * self.far.curve_steer()
                elif far is not None:
                    err, source, state = self.far.pursuit_steer(), 'far', '먼 기준선의 주시점으로 가는 중 (웹캠)'
                elif c_err is not None:
                    err, source, state = c_err, 'lidar', 'LiDAR 로 통로 가운데 유지'
                else:
                    source = 'none'
                    state = '기준선·벽 없음 — 직진' if (frame is not None or lidar_on) else '카메라·LiDAR 꺼짐 — 직진'
            elif mode == 'depth':
                source = 'depth'
                dn = self._dnav if (self._dnav is not None and now - self._dnav_t < cfg.DEPTH_STALE_SEC) else None
                if not on['depth']:
                    speed, state = 0, '깊이 카메라가 꺼져 있음'
                elif dn is None:
                    speed, state = 0, '깊이 영상 기다리는 중'
                elif dn['blocked']:
                    speed, state = 0, '모든 방향 막힘 (%d cm) — 정지' % dn['clear']
                else:
                    err = self.dnav.steer_error()
                    speed = int(speed * self.dnav.speed_factor())
                    way = '정면' if abs(dn['theta']) < 3 else ('오른쪽 %d°' % dn['theta'] if dn['theta'] > 0 else '왼쪽 %d°' % -dn['theta'])
                    state = '깊이로 장애물 피하는 중 — %s, 여유 %d cm' % (way, dn['clear'])
            elif mode == 'ai':
                source = 'ai'
                ai_state = self.ai.state()
                ai_off = self.ai.offset(now)
                if frame is None:
                    speed, state = 0, '카메라가 꺼져 있어 AI 모델이 볼 수 없음'
                elif ai_state == 'missing':
                    speed, state = 0, 'AI 모델 파일이 없음 (%s)' % self.ai.name
                elif ai_state in ('idle', 'loading'):
                    speed, state = 0, 'AI 모델 불러오는 중… (처음 한 번, 수십 초)'
                elif ai_state == 'error':
                    speed, state = 0, 'AI 모델 오류 — 다시 고르면 재시도'
                elif ai_off is None:
                    speed, state = 0, 'AI 예측 기다리는 중'
                else:
                    err, state = ai_off, 'AI 모델로 주행 중'
            else:   # laser
                source = 'laser'
                if frame is None:
                    speed, state = 0, '카메라가 꺼져 있어 레이저를 볼 수 없음'
                elif self.laser.arrived:
                    speed, state = 0, '레이저 지점 도착'
                elif laser is not None:
                    err = self.laser.last[0]
                    if laser['y'] >= cfg.LASER_NEAR_Y:
                        speed = int(speed * cfg.LASER_NEAR_FACTOR)
                    state = '레이저 점으로 가는 중'
                else:
                    speed, state = 0, '레이저 점을 찾는 중 — 바닥에 비춰 주세요'
            if not go:
                speed = 0
                state = state if (mode == 'laser' and self.laser.arrived) else '대기 — 출발을 누르세요'

            # ---- PID 조향 (출처가 바뀌면 그 PID 를 새로 시작)
            target = 0.0
            if go and err is not None and source in self.pids:
                pid = self.pids[source]
                if source != self._pid_src:
                    pid.reset()
                    self._pid_src = source
                with self._lock:
                    out = pid.update(clip(err, -1.0, 1.0), now)
                target = clip(out + (ff or 0.0), -1.0, 1.0)
                pp, ii, dd = pid.terms
                self._pid_info = {'source': source, 'err': round(err, 3), 'p': round(pp, 3),
                                  'i': round(ii, 3), 'd': round(dd, 3), 'ff': round(ff or 0.0, 3),
                                  'out': round(target, 3)}
            else:
                self._pid_src = None
                self._pid_info = None
            # 조향을 부드럽게 (한 주기 최대 STEER_RATE)
            self._auto_steer = clip(target, self._auto_steer - cfg.STEER_RATE, self._auto_steer + cfg.STEER_RATE)
            steer = self._auto_steer if go else 0.0

        # ------------------------------------------------------------ 곡선 전 감속 (웹캠이 본 먼 기준선)
        curve_slow = ''
        if go and mode in ('auto', 'ai') and far is not None and speed > 0:
            k = self.far.speed_factor()
            if k < 0.99:
                speed = int(speed * k)
                curve_slow = '앞 곡선 (곡률 %.2f) — %d%% 로 감속' % (far['curvature'], round(k * 100))

        # ------------------------------------------------------------ 1 m 감속 (LiDAR)
        slow = curve_slow
        zone_front = _min(ld_front, dep_front)  # 1 m 감속: LiDAR·깊이 카메라
        if speed > 0 and zone_front is not None and zone_front < cfg.SLOW_ZONE_CM:
            speed = int(speed * cfg.SLOW_ZONE_FACTOR)
            slow = '전방 %d cm — 감속, 정지 준비' % zone_front
        elif speed < 0 and ld_rear is not None and ld_rear < cfg.SLOW_ZONE_CM:
            speed = int(speed * cfg.SLOW_ZONE_FACTOR)
            slow = '후방 %d cm — 감속, 정지 준비' % ld_rear

        # ------------------------------------------------------------ 정지 조건
        blocked = ''
        if not alive:
            speed = 0
        if self._battery is not None and self._battery < cfg.BATTERY_LOW_V:
            speed, blocked = 0, '배터리 부족'
        elif not override:
            if speed > 0 and front is not None and front < cfg.STOP_DIST:
                speed, blocked = 0, '전방 장애물'
                if mode == 'laser':             # 레이저가 벽·물체 위에 있으면 그 앞이 목적지
                    self.laser.arrived = True
            elif speed < 0 and rear is not None and rear < cfg.REAR_MIN_DIST:
                speed, blocked = 0, '후방 장애물'
        if 0 < abs(speed) < cfg.MIN_SPEED:      # 너무 느리면 모터가 돌지 않음
            speed = cfg.MIN_SPEED if speed > 0 else -cfg.MIN_SPEED

        self.hw.drive(speed, clip(steer + cfg.STEER_TRIM, -1.0, 1.0))

        # ------------------------------------------------------------ 주행 화면 (예상 경로·장애물, 10Hz)
        want = speed if speed != 0 else (self._speed if gear == 'D' and alive else 0)
        if want != 0:
            self._dir = 1 if want > 0 else -1
        self._n_step += 1
        if self._n_step % 2 == 0 or self._scene is None:
            scene_pts = points if sectors is not None else (self.dnav.scene_points() if self._dnav is not None else [])
            self._scene = self.scene.build(steer, speed, self._dir, scene_pts,
                                           us_front, us_rear, gear)
            if far is not None:                 # 주행 화면에 먼 기준선 (cm)
                self._scene['far'] = [[int(round(x * 100)), int(round(y * 100))] for x, y in far['points']]

        # ------------------------------------------------------------ 영상 (분석 결과 표시)
        shown = frame
        if frame is not None and (mode != 'manual' or overlay):
            label = {'manual': 'MANUAL', 'auto': 'AUTO', 'laser': 'LASER', 'ai': 'AI', 'depth': 'DEPTH'}[mode]
            if mode != 'manual':
                label += ' ' + {'line': 'line', 'lidar': 'lidar-center', 'laser': 'target',
                                'ai': 'model', 'depth': 'avoid', 'none': 'straight'}.get(source, '')
                if not go:
                    label += ' (ready)'
            if slow:
                label += ' | SLOW'
            shown = draw_overlay(frame, cfg, line=line, laser=self.laser.current(now) if laser else None,
                                 steer=steer if mode != 'manual' else None, text=label, mode=mode)
            ai_off = self.ai.offset(now) if mode == 'ai' else None
            if ai_off is not None:              # 모델이 가리키는 방향 (매뉴얼 예제처럼 파란 원)
                W = shown.shape[1]
                cv2.circle(shown, (int((ai_off + 1) / 2.0 * W), 150), 7, (255, 0, 0), 2)
        jpg = None
        if shown is not None:
            ok, buf = cv2.imencode('.jpg', shown, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
            if ok:
                jpg = buf.tobytes()
        r = lambda v: None if v is None else int(round(v))
        with self._lock:
            if jpg is not None and self._sensors['camera']:   # 그사이 꺼졌으면 버림
                self._jpeg = jpg
                self._frame = shown
                self._jpeg_id += 1
            self._status = {
                'sensors': dict(self._sensors), 'lidar_available': self.lidar is not None,
                'camera': {'fps': None if self._cam_fps is None else round(self._cam_fps, 1),
                           'size': self._cam_size} if on['camera'] else None,
                'ultra': {'front': r(us_front), 'rear': r(us_rear)} if on['ultrasonic'] else None,
                # 장애물 정지에 쓸 센서가 켜져 있는지 (전방: 초음파 또는 LiDAR, 후방: 초음파 또는 LiDAR)
                'guard': {'front': on['ultrasonic'] or on['lidar'] or (on['depth'] and cfg.DEPTH_STOP_USE),
                          'rear': on['ultrasonic'] or on['lidar']},
                'limits': {'stop': cfg.STOP_DIST, 'slow': cfg.SLOW_DIST, 'zone': cfg.SLOW_ZONE_CM,
                           'rear': cfg.REAR_MIN_DIST, 'max': cfg.ULTRA_MAX},
                'speed': speed, 'steer': round(steer, 2), 'connected': alive,
                'front': r(front), 'rear': r(rear),
                'lidar': None if sectors is None else {
                    'left': r(sectors.left), 'front': r(ld_front), 'right': r(sectors.right),
                    'rear': r(ld_rear)},
                'mode': mode, 'running': go,
                'assist': {
                    'source': source, 'state': state, 'slow': slow,
                    'arrived': mode == 'laser' and self.laser.arrived,
                    'line': None if line is None else {
                        'found': self.line.found(), 'offset': round(line.offset, 2),
                        'confidence': round(line.confidence, 2)},
                    'laser': self.laser.current(now) if laser is not None else None,
                    'walls': {'left': r(side[0]), 'right': r(side[1])},
                },
                'ai': self.ai.status(),
                'webcam': {'fps': None if self._web_fps is None else round(self._web_fps, 1),
                           'size': self._web_size} if on['webcam'] else None,
                'webcam_available': self.hw.has_webcam(),
                'depth': {'fps': None if self._dep_fps is None else round(self._dep_fps, 1),
                          'front': None if self._dep_front is None else int(round(self._dep_front)),
                          'too_close': self._dep_close_t is not None, 'stop_use': cfg.DEPTH_STOP_USE}
                         if on['depth'] else None,
                'depth_available': self.hw.has_depthcam(),
                'camera_name': self.hw.camera_name(),
                'gps': _gps_brief(self.hw.gps_fix()) if on['gps'] else None,
                'gps_available': self.hw.has_gps(),
                'dnav': None if self._dnav is None else dict((k, self._dnav[k]) for k in (
                    'theta', 'clear', 'front', 'blocked', 'floor_cm', 'n_obst')),
                'far': None if far is None else dict((k, far[k]) for k in (
                    'lookahead', 'heading_deg', 'curvature', 'range', 'length', 'confidence')),
                'pid': self._pid_info if mode != 'manual' else None,
                'scene': self._scene,
                'battery': self._battery, 'blocked': blocked, 'override': override,
                'max_speed': self.max_speed,
                'loop_ms': None if self._loop_ms is None else int(round(self._loop_ms)),
                'gear': self._gear, 'https_port': self.https_port,
            }


PID_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'pid_gains.json')


def load_pid_gains():
    """웹 화면에서 조정해 저장한 PID 게인 (없으면 빈 dict -> config.PID_GAINS 사용)."""
    try:
        with open(PID_FILE) as f:
            data = json.load(f)
        return dict((k, [float(x) for x in v][:3]) for k, v in data.items() if len(v) >= 3)
    except (IOError, OSError, ValueError, TypeError, AttributeError):
        return {}


def save_pid_gains(gains):
    try:
        tmp = PID_FILE + '.tmp'
        with open(tmp, 'w') as f:
            json.dump(gains, f, indent=1)
        os.replace(tmp, PID_FILE)
    except (IOError, OSError) as e:
        print('[teleop] PID 게인 저장 실패: %s' % e)


def _min(a, b):
    if a is None:
        return b
    if b is None:
        return a
    return min(a, b)


# ---------------------------------------------------------------------- 블루투스 (RFCOMM)
# 요청 (PC -> 차) : JSON 한 줄  {"speed":40, "steer":0.3, "override":false, "have":12}
#                   have = PC 가 이미 받은 영상 번호 (같으면 영상을 다시 보내지 않음)
# 응답 (차 -> PC) : JSON 한 줄  {상태..., "frame":13, "jpeg":8123}  + 이어서 jpeg 바이트
# PC 는 응답을 받은 뒤 다음 요청을 보냅니다. 연결이 끊기면 데드맨으로 차가 멈춥니다.

def bt_listen(channel):
    s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
    s.bind((socket.BDADDR_ANY, channel))
    s.listen(1)
    return s


def bt_adapter_set(prop, dbus_value):
    """BlueZ 어댑터 속성 변경 (root 불필요). 예: bt_adapter_set('Pairable', 'boolean:false')"""
    subprocess.call(['dbus-send', '--system', '--dest=org.bluez', '--print-reply', '/org/bluez/hci0',
                     'org.freedesktop.DBus.Properties.Set', 'string:org.bluez.Adapter1',
                     'string:' + prop, 'variant:' + dbus_value],
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def bt_make_connectable():
    """PC 가 언제든 다시 연결할 수 있게 하되, 새 기기의 페어링은 막습니다.
    (BlueZ 는 '검색 허용' 일 때만 연결을 받으므로 검색은 켜 두고 페어링은 끔)"""
    bt_adapter_set('Pairable', 'boolean:false')
    bt_adapter_set('DiscoverableTimeout', 'uint32:0')
    bt_adapter_set('Discoverable', 'boolean:true')


def bt_paired_addresses():
    try:
        out = subprocess.check_output(['bluetoothctl', 'paired-devices'], timeout=5)
    except (OSError, subprocess.SubprocessError):
        return set()
    return set(w.upper() for w in out.decode('utf-8', 'replace').split()
               if len(w) == 17 and w.count(':') == 5)


def bt_pair_window(seconds):
    """seconds 동안 새 PC 의 페어링 요청을 자동 수락합니다 (--bt-pair)."""
    agent = subprocess.Popen(['bluetoothctl'], stdin=subprocess.PIPE,
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def say(cmd):
        agent.stdin.write((cmd + '\n').encode('ascii'))
        agent.stdin.flush()

    try:
        say('agent NoInputNoOutput')
        time.sleep(1)
        say('default-agent')
        time.sleep(1)
        bt_adapter_set('Pairable', 'boolean:true')
        bt_adapter_set('Discoverable', 'boolean:true')
        print('[teleop] %d초 동안 페어링을 받습니다. PC 의 블루투스 설정에서 "%s" 를 추가하세요.'
              % (seconds, socket.gethostname()))
        end = time.time() + seconds
        while time.time() < end:
            time.sleep(2)
            say('yes')          # 에이전트의 "Authorize ... (yes/no)" 질문에 응답
    except (OSError, ValueError):
        pass
    finally:
        bt_adapter_set('Pairable', 'boolean:false')
        try:
            say('quit')
        except (OSError, ValueError):
            pass
        agent.kill()
        print('[teleop] 페어링 창을 닫았습니다. 페어링된 PC: %s'
              % (', '.join(sorted(bt_paired_addresses())) or '없음'))


def tcp_listen(port):
    """블루투스 없이 같은 프로토콜을 시험할 때 (--bt-tcp)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(('0.0.0.0', port))
    s.listen(1)
    return s


def serve_link(listener, teleop, name, allow=None):
    """PC 한 대씩 받아 명령을 전달하고 상태·영상을 돌려줍니다 (스레드에서 실행).
    allow 가 있으면 allow() 에 들어 있는 주소(페어링된 PC)만 받습니다."""
    while True:
        conn, addr = listener.accept()
        if allow is not None and addr[0].upper() not in allow():
            print('[teleop] %s 거부: %s (페어링되지 않은 기기)' % (name, addr[0]))
            conn.close()
            continue
        print('[teleop] %s 연결: %s' % (name, addr[0]))
        conn.settimeout(2.0)
        rfile = conn.makefile('rb')
        try:
            while True:
                line = rfile.readline(1024)
                if not line:
                    break
                req = json.loads(line.decode('utf-8'))
                teleop.command(float(req.get('speed', 0)), float(req.get('steer', 0)),
                               bool(req.get('override', False)), req.get('mode', 'manual'),
                               bool(req.get('overlay', False)), client='bluetooth',
                               stop=bool(req.get('stop', False)))
                fid, jpg = teleop.small_jpeg()
                if jpg is None or fid == req.get('have'):
                    jpg = b''
                st = teleop.status()
                st['frame'] = fid
                st['jpeg'] = len(jpg)
                conn.sendall(json.dumps(st).encode('utf-8') + b'\n' + jpg)
        except (OSError, ValueError) as e:
            print('[teleop] %s 오류: %s' % (name, e))
        finally:
            rfile.close()
            conn.close()
            print('[teleop] %s 연결 끊김' % name)


def start_link(listener, teleop, name, allow=None):
    t = threading.Thread(target=serve_link, args=(listener, teleop, name, allow))
    t.daemon = True
    t.start()


CERT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '.cert')


def ensure_cert():
    """자체 서명 인증서 (처음 한 번 openssl 로 만듦). 반환: (cert, key) 또는 None"""
    cert, key = os.path.join(CERT_DIR, 'teleop.crt'), os.path.join(CERT_DIR, 'teleop.key')
    if os.path.exists(cert) and os.path.exists(key):
        return cert, key
    try:
        if not os.path.isdir(CERT_DIR):
            os.makedirs(CERT_DIR)
        subprocess.check_call(['openssl', 'req', '-x509', '-newkey', 'rsa:2048', '-nodes', '-days', '3650',
                               '-subj', '/CN=autocar', '-keyout', key, '-out', cert],
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=60)
        os.chmod(key, 0o600)
        return cert, key
    except (OSError, subprocess.SubprocessError) as e:
        print('[teleop] https 인증서를 만들 수 없습니다 (openssl): %s' % e)
        return None


def start_https(port, teleop):
    """같은 화면을 https 로도 엽니다 (휴대폰 기울기 센서는 https 에서만 허용됨). 반환: 포트 또는 None"""
    import ssl
    pair = ensure_cert()
    if pair is None:
        return None
    try:
        ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        ctx.load_cert_chain(*pair)
        srv = Server(('0.0.0.0', port), make_handler(teleop))
        # 핸드셰이크는 요청 스레드에서 (느린 기기가 다른 접속을 막지 않도록)
        srv.socket = ctx.wrap_socket(srv.socket, server_side=True, do_handshake_on_connect=False)
    except (OSError, ssl.SSLError) as e:
        print('[teleop] https 를 열 수 없습니다: %s' % e)
        return None
    t = threading.Thread(target=srv.serve_forever)
    t.daemon = True
    t.start()
    return port


def local_addresses():
    """접속 주소 안내용 [(인터페이스, IPv4)] — wlan0 이 핫스팟, eth0 이 PC 유선."""
    try:
        out = subprocess.check_output(['ip', '-4', '-o', 'addr', 'show', 'up'], timeout=3)
    except (OSError, subprocess.SubprocessError):
        return [('?', '<AutoCar IP>')]
    found = []
    for line in out.decode('utf-8', 'replace').splitlines():
        parts = line.split()
        if len(parts) > 3 and parts[1] in ('wlan0', 'eth0'):
            found.append((parts[1], parts[3].split('/')[0]))
    return found or [('?', '<AutoCar IP>')]


def main():
    p = argparse.ArgumentParser(description='AutoCar III 원격 조종 (브라우저)')
    p.add_argument('--sim', action='store_true', help='PC 시뮬레이션 (pop 라이브러리 불필요)')
    p.add_argument('--sim-line', action='store_true', help='시뮬레이션: 가운데 기준선 그리기')
    p.add_argument('--sim-laser', type=float, metavar='M', help='시뮬레이션: M 미터 앞 바닥에 레이저 점')
    p.add_argument('--sim-walls', type=float, metavar='M', help='시뮬레이션: 좌우 M 미터에 벽 (LiDAR)')
    p.add_argument('--sim-obstacle', type=float, metavar='M', help='시뮬레이션: M 미터 앞에 장애물')
    p.add_argument('--webcam', action='store_true', help='먼 거리 웹캠 사용 (기본은 꺼짐: 느려짐)')
    p.add_argument('--no-depth', action='store_true', help='깊이 카메라(RealSense)를 쓰지 않음 (주 카메라도 CSI 로)')
    p.add_argument('--csi', action='store_true', help='주 카메라로 RealSense 컬러 대신 기존 CSI 카메라 사용')
    p.add_argument('--no-gps', action='store_true', help='GPS 를 쓰지 않음')
    p.add_argument('--sim-depth', action='store_true', help='시뮬레이션: 깊이 카메라 흉내 (바닥·벽·장애물)')
    p.add_argument('--sim-ai', action='store_true',
                   help='시뮬레이션: AI 주행에 가짜 모델 사용 (OpenCV 선 검출을 느리게 돌림)')
    p.add_argument('--port', type=int, default=8080)
    p.add_argument('--https-port', type=int, default=8443,
                   help='https 포트 (휴대폰 기울기 센서는 https 에서만 동작). 0 이면 끔')
    p.add_argument('--max-speed', type=int, default=60, help='브라우저에서 낼 수 있는 최대 속도 (0~99)')
    p.add_argument('--lidar', action='store_true',
                   help='시작할 때 LiDAR 를 켬 (꺼져 있어도 화면 스위치로 켤 수 있음)')
    p.add_argument('--no-lidar-hw', action='store_true', help='LiDAR 를 아예 연결하지 않음')
    p.add_argument('--bluetooth', action='store_true',
                   help='블루투스(RFCOMM)로도 조종 받기 (PC 에서 bt_remote.py 실행)')
    p.add_argument('--bt-channel', type=int, default=BT_CHANNEL, help='RFCOMM 채널 (기본 %d)' % BT_CHANNEL)
    p.add_argument('--bt-pair', type=int, nargs='?', const=120, metavar='SEC',
                   help='시작 후 SEC초(기본 120) 동안 새 PC 의 블루투스 페어링 받기')
    p.add_argument('--bt-tcp', type=int, metavar='PORT',
                   help='블루투스 대신 TCP 로 같은 프로토콜 열기 (시험용)')
    args = p.parse_args()

    cfg = Config()
    cfg.USE_LIDAR = not args.no_lidar_hw
    cfg.USE_WEBCAM = args.webcam or cfg.USE_WEBCAM
    cfg.USE_DEPTH_CAM = cfg.USE_DEPTH_CAM and not args.no_depth     # 연결은 해 두고, 모터는 스위치로 켜고 끔
    cfg.USE_GPS = cfg.USE_GPS and not args.no_gps
    if args.csi or args.no_depth:
        use_csi_camera(cfg)
    if args.sim:
        from hardware import SimCar
        hw = SimCar(cfg, center_line=args.sim_line, laser_at=args.sim_laser, walls=args.sim_walls,
                    webcam=args.webcam or cfg.USE_WEBCAM, depth=args.sim_depth,
                    obstacle_at=args.sim_obstacle)
    else:
        from hardware import RealCar
        hw = RealCar(cfg)

    if args.sim:
        ai_name, ai_spec = 'SimTrackModel', (('sim', None) if args.sim_ai else None)
    else:
        ai_name, ai_spec = track_model_spec(cfg, os.path.dirname(os.path.abspath(__file__)))
    ai = AiSteer(cfg, ai_spec, ai_name)
    print('[teleop] AI 주행: %s' % ('%s 준비됨 (처음 고를 때 별도 프로세스로 불러옴)' % ai_name if ai_spec else '%s 없음 — 버튼 비활성' % ai_name))
    teleop = Teleop(hw, cfg, max_speed=int(clip(args.max_speed, cfg.MIN_SPEED, 99)), lidar_on=args.lidar, ai=ai)
    teleop.start()
    if args.bluetooth or args.bt_pair:
        try:
            start_link(bt_listen(args.bt_channel), teleop, '블루투스', allow=bt_paired_addresses)
            bt_make_connectable()
            print('[teleop] 블루투스 대기 중: 채널 %d, 페어링된 PC 만 허용 (%s)'
                  % (args.bt_channel, ', '.join(sorted(bt_paired_addresses())) or '아직 없음 → --bt-pair'))
        except (OSError, AttributeError) as e:
            print('[teleop] 블루투스를 열 수 없습니다: %s' % e)
        if args.bt_pair:
            t = threading.Thread(target=bt_pair_window, args=(args.bt_pair,))
            t.daemon = True
            t.start()
    if args.bt_tcp:
        start_link(tcp_listen(args.bt_tcp), teleop, 'TCP')
        print('[teleop] TCP 시험 포트 %d 대기 중' % args.bt_tcp)
    teleop.sim = args.sim
    server = Server(('0.0.0.0', args.port), make_handler(teleop))
    if args.https_port:
        teleop.https_port = start_https(args.https_port, teleop)
    print('[teleop] 브라우저에서 접속하세요 (Ctrl+C 로 종료):')
    for name, ip in local_addresses():
        print('[teleop]   %-6s http://%s:%d' % (name, ip, args.port))
        if teleop.https_port:
            print('[teleop]          https://%s:%d   (휴대폰 기울기 조종용)' % (ip, teleop.https_port))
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
