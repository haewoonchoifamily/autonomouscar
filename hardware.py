# -*- coding: utf-8 -*-
"""
하드웨어 계층.

RealCar : 매뉴얼의 pop 라이브러리(Pilot.AutoCar, Camera, LiDAR.Rplidar)를 감싼 실제 차량
SimCar  : PC 에서 pop 없이 로직을 시험하기 위한 간단한 시뮬레이터
          (카메라 영상·초음파·LiDAR·yaw 를 흉내 냄)

두 클래스는 같은 메서드를 제공하므로 autodrive.py 는 어느 쪽이든 그대로 사용합니다.
"""
import math
import os
import time

import cv2
import numpy as np


def _clip(v, lo, hi):
    return max(lo, min(hi, v))


def find_realsense():
    """RealSense 의 (컬러 장치, 깊이 장치) 경로. 없으면 (None, None).
    깊이 노드는 by-id 링크가 없어서, RealSense 노드마다 Z16 으로 열어 보고 되는 것을 씀."""
    import glob
    nodes = []
    for d in sorted(glob.glob('/sys/class/video4linux/video*')):
        try:
            with open(os.path.join(d, 'name')) as f:
                name = f.read()
        except IOError:
            continue
        if 'RealSense' in name:
            nodes.append('/dev/' + os.path.basename(d))
    if not nodes:
        return None, None
    color = None
    for link in glob.glob('/dev/v4l/by-id/*RealSense*video-index0'):
        color = os.path.realpath(link)
    depth = None
    from v4l2_raw import RawCapture
    for n in nodes:
        if n == color:
            continue
        try:
            RawCapture(n, 424, 240, 'Z16 ', nbuf=2).close()
            depth = n
            break
        except Exception:
            continue
    return color, depth


class DepthCam(object):
    """RealSense 컬러(OpenCV)와 깊이(V4L2 직접, mm)를 각각의 스레드에서 읽어 최신 것만 보관.
    v2: 컬러는 주 카메라(저해상도 CSI 카메라 대신)로 쓰므로 해상도를 따로 정하고, 컬러·깊이를 따로 켜고 끔."""

    def __init__(self, cfg, color_dev, depth_dev):
        import threading
        self.cfg = cfg
        self.color_dev, self.depth_dev = color_dev, depth_dev
        self._lock = threading.Lock()
        self._color = self._depth = None
        self._id = 0
        self._cid = 0
        self._color_on = True
        self._depth_on = True
        self._running = True
        for fn in (self._color_loop, self._depth_loop):
            t = threading.Thread(target=fn)
            t.daemon = True
            t.start()

    def _color_loop(self):
        c, cap = self.cfg, None
        while self._running:
            if not self._color_on or self.color_dev is None:
                if cap is not None:
                    cap.release()
                    cap = None
                time.sleep(0.2)
                continue
            if cap is None:
                cap = cv2.VideoCapture(self.color_dev, cv2.CAP_V4L2)
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'YUYV'))
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, getattr(c, 'RS_COLOR_W', c.DEPTH_W))
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, getattr(c, 'RS_COLOR_H', c.DEPTH_H))
                cap.set(cv2.CAP_PROP_FPS, getattr(c, 'RS_COLOR_FPS', c.DEPTH_FPS))
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                if not cap.isOpened():
                    cap = None
                    time.sleep(2.0)
                    continue
            ok, img = cap.read()
            if not ok:
                cap.release()
                cap = None
                time.sleep(0.5)
                continue
            with self._lock:
                self._color = img
                self._cid += 1

    def _depth_loop(self):
        from v4l2_raw import RawCapture
        c, cap = self.cfg, None
        while self._running:
            if not self._depth_on or self.depth_dev is None:
                if cap is not None:
                    cap.close()
                    cap = None
                time.sleep(0.2)
                continue
            if cap is None:
                try:
                    cap = RawCapture(self.depth_dev, c.DEPTH_W, c.DEPTH_H, 'Z16 ', fps=c.DEPTH_FPS)
                except Exception as e:
                    print('[hw] 깊이 카메라를 열 수 없습니다: %s' % e)
                    time.sleep(3.0)
                    continue
            z = cap.read()
            if z is None:
                continue
            with self._lock:
                self._depth = z
                self._id += 1

    def enable(self, on):
        self.enable_color(on)
        self.enable_depth(on)

    def enable_color(self, on):
        self._color_on = bool(on)
        if not on:
            with self._lock:
                self._color = None

    def enable_depth(self, on):
        self._depth_on = bool(on)
        if not on:
            with self._lock:
                self._depth = None

    def latest(self):
        """(깊이 프레임 번호, 컬러 BGR 또는 None, 깊이 mm uint16 또는 None)"""
        with self._lock:
            return self._id, self._color, self._depth

    def color(self):
        """(컬러 프레임 번호, 컬러 BGR 또는 None)"""
        with self._lock:
            return self._cid, self._color

    def close(self):
        self._running = False


class Webcam(object):
    """USB 웹캠을 별도 스레드에서 계속 읽어 최신 프레임만 보관 (먼 거리 주행용)."""

    def __init__(self, cfg):
        import threading
        self.cfg = cfg
        self._lock = threading.Lock()
        self._frame = None
        self._id = 0
        self._on = True
        self._cap = None
        self._running = True
        self._t = threading.Thread(target=self._loop)
        self._t.daemon = True
        self._t.start()

    def _open(self):
        cap = cv2.VideoCapture(self.cfg.WEBCAM_DEV, cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.cfg.WEBCAM_W)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.cfg.WEBCAM_H)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        return cap if cap.isOpened() else None

    def _loop(self):
        while self._running:
            if not self._on:
                if self._cap is not None:
                    self._cap.release()
                    self._cap = None
                time.sleep(0.2)
                continue
            if self._cap is None:
                self._cap = self._open()
                if self._cap is None:
                    time.sleep(2.0)
                    continue
            ok, img = self._cap.read()
            if not ok:
                self._cap.release()
                self._cap = None
                time.sleep(0.5)
                continue
            with self._lock:
                self._frame = img
                self._id += 1

    def enable(self, on):
        self._on = bool(on)
        if not on:
            with self._lock:
                self._frame = None

    def latest(self):
        with self._lock:
            return self._id, self._frame

    def close(self):
        self._running = False


class RealCar(object):
    def __init__(self, cfg):
        from pop import Pilot   # Jetson(AutoCar)에만 설치되어 있음

        self.cfg = cfg
        self.car = Pilot.AutoCar()
        # 매뉴얼 3장 setSensorStatus: 필요한 센서값을 MCU 에서 받아오도록 설정
        self.car.setSensorStatus(ultrasonic=1, axis9=1, euler=1, battery=1, cds=1)
        self.cam = None             # 기존 CSI 카메라 (RealSense 컬러가 없을 때만 씀)
        self.lidar = None
        if cfg.USE_LIDAR:
            # pop 의 LiDAR 라이브러리는 포트를 열 수 없으면 예외 대신 프로세스를 죽이므로 먼저 확인
            if not os.access(cfg.LIDAR_PORT, os.R_OK | os.W_OK):
                print('[hw] %s 에 접근할 수 없습니다 -> 초음파만 사용 '
                      '(README 의 LiDAR 권한 설정 참고)' % cfg.LIDAR_PORT)
            else:
                try:
                    from pop import LiDAR
                    lidar = LiDAR.Rplidar(cfg.LIDAR_PORT)   # 생성자에서 connect 까지 수행
                    lidar.startMotor()
                    self.lidar = lidar
                except Exception as e:      # LiDAR 는 옵션 부품
                    print('[hw] LiDAR 를 사용할 수 없습니다 -> 초음파만 사용: %s' % e)
        self._lamp = None
        self.depthcam = None
        if getattr(cfg, 'USE_DEPTH_CAM', False):
            try:
                color, depth = find_realsense()
            except Exception as e:
                color = depth = None
                print('[hw] RealSense 확인 실패: %s' % e)
            if color or depth:
                self.depthcam = DepthCam(cfg, color, depth)
                print('[hw] 깊이 카메라 RealSense: 컬러 %s, 깊이 %s' % (color, depth))
        # 주 카메라: RealSense 컬러 (없으면 기존 CSI 카메라로)
        self.rs_color = (getattr(cfg, 'CAMERA_SOURCE', 'realsense') == 'realsense'
                         and self.depthcam is not None and self.depthcam.color_dev is not None)
        if self.rs_color:
            print('[hw] 주 카메라: RealSense 컬러 %dx%d' % (cfg.RS_COLOR_W, cfg.RS_COLOR_H))
        else:
            from pop import Camera
            from config import use_csi_camera
            use_csi_camera(cfg)         # 차선 영역·화각 등을 CSI 카메라 값으로
            self.cam = Camera(cfg.CSI_W, cfg.CSI_H)
            print('[hw] 주 카메라: CSI 카메라 %dx%d (RealSense 컬러 없음)' % (cfg.CSI_W, cfg.CSI_H))
        self.gps = None
        if getattr(cfg, 'USE_GPS', False):
            from gps import GPS
            self.gps = GPS(cfg)
        self.webcam = None
        if getattr(cfg, 'USE_WEBCAM', False) and os.path.exists(cfg.WEBCAM_DEV):
            self.webcam = Webcam(cfg)
        elif getattr(cfg, 'USE_WEBCAM', False):
            print('[hw] 웹캠 %s 이 없습니다 -> 먼 거리 주행 끔' % cfg.WEBCAM_DEV)

    # ---------------------------------------------------------------- 센서
    def frame(self):
        if self.rs_color:
            img = self.depthcam.color()[1]
        else:
            img = self.cam.value
        return None if img is None else img.copy()

    def camera_name(self):
        return 'RealSense' if self.rs_color else 'CSI'

    def camera_enable(self, on):
        """주 카메라 켜고 끄기 (RealSense 컬러면 USB 대역폭·CPU 도 아낌)"""
        if self.rs_color:
            self.depthcam.enable_color(on)

    def has_gps(self):
        return self.gps is not None

    def gps_enable(self, on):
        if self.gps is not None:
            self.gps.enable(on)

    def gps_fix(self):
        return self.gps.latest() if self.gps is not None else None

    def gps_track(self):
        return self.gps.track() if self.gps is not None else []

    def gps_clear(self):
        if self.gps is not None:
            self.gps.clear_track()

    def has_webcam(self):
        return self.webcam is not None

    def has_depthcam(self):
        return self.depthcam is not None

    def depthcam_enable(self, on):
        if self.depthcam is not None:
            self.depthcam.enable_depth(on)

    def depthcam_frame(self):
        return self.depthcam.latest() if self.depthcam is not None else (0, None, None)

    def webcam_enable(self, on):
        if self.webcam is not None:
            self.webcam.enable(on)

    def webcam_frame(self):
        """(프레임 번호, 영상) — 웹캠이 없거나 꺼져 있으면 (번호, None)."""
        return self.webcam.latest() if self.webcam is not None else (0, None)

    def ultrasonic(self):
        """(전방, 후방) cm. 매뉴얼 출력 예: [172, 14]"""
        v = self.car.getUltrasonic()
        if isinstance(v, (list, tuple)):
            front = v[0] if len(v) > 0 else None
            rear = v[1] if len(v) > 1 else None
            return front, rear
        return v, None

    def lidar_scan(self):
        """[(각도°, 거리mm, 품질), ...] 1회전 분량. LiDAR 가 없으면 None"""
        if self.lidar is None:
            return None
        # pop 은 numpy 배열을 돌려주므로 'if vectors:' 판정이 가능한 리스트로 바꿈
        return [tuple(v) for v in self.lidar.getVectors()]

    def has_lidar(self):
        return self.lidar is not None

    def lidar_motor(self, on):
        if self.lidar is not None:
            if on:
                self.lidar.startMotor()
            else:
                self.lidar.stopMotor()

    def yaw(self):
        try:
            return float(self.car.getEuler('yaw'))
        except Exception:
            return None

    def light(self):
        try:
            return float(self.car.getLight())
        except Exception:
            return None

    def battery(self):
        try:
            v = self.car.getBattery()       # [전압, 온도]
            return float(v[0]) if isinstance(v, (list, tuple)) else float(v)
        except Exception:
            return None

    # ---------------------------------------------------------------- 구동
    def drive(self, speed, steer):
        """speed: -99~99 (음수=후진), steer: -1(좌)~1(우)"""
        self.car.steering = _clip(steer, -1.0, 1.0)
        s = int(round(_clip(speed, -99, 99)))
        if s > 0:
            self.car.forward(s)
        elif s < 0:
            self.car.backward(-s)
        else:
            self.car.stop()

    def stop(self):
        self.car.stop()

    def lamp(self, front, rear):
        state = (int(front), int(rear))
        if state != self._lamp:
            self.car.setLamp(*state)
            self._lamp = state

    def beep(self):
        try:
            self.car.alarm(scale=4, pitch=8, duration=0.2)
        except Exception:
            pass

    def close(self):
        try:
            self.car.stop()
            self.car.steering = 0
            self.lamp(0, 0)
        finally:
            if self.lidar is not None:
                self.lidar.stopMotor()
            if self.webcam is not None:
                self.webcam.close()
            if self.depthcam is not None:
                self.depthcam.close()
            if self.gps is not None:
                self.gps.close()


class SimCar(object):
    """
    차선 좌표계 기반의 간단한 시뮬레이터.

    e   : 차선 중앙에서의 횡방향 오차 (m, +는 오른쪽)
    psi : 차선 방향 대비 차량 방향 (rad, +는 오른쪽으로 돌아감)
    곡률 k(s) 가 바뀌는 도로를 따라가며, 카메라 영상은 원근을 흉내 낸 2차원 그림으로 그립니다.
    obstacle_at 를 주면 해당 주행거리 지점 차선 중앙(오른쪽 반쪽)에 장애물이 놓입니다.
    """

    LANE_HALF = 0.20            # m
    MAX_CURV = 2.2              # steer=1 일 때 곡률 (1/m)
    SPEED_SCALE = 0.012         # speed 1 당 m/s

    def __init__(self, cfg, obstacle_at=None, seed=0, center_line=False, laser_at=None, walls=None,
                 webcam=True, depth=False):
        self.cfg = cfg
        self.center_line = center_line  # 차선 가운데에 기준선을 그림
        self.laser_at = laser_at        # 이 주행거리(m) 지점 바닥에 녹색 레이저 점
        self.laser_lat = 0.10           # 레이저 점의 가로 위치 (m, + 오른쪽)
        self.walls = walls              # 차선 중앙에서 좌우 벽까지 거리(m). LiDAR 에 보임
        self.rng = np.random.RandomState(seed)
        self.e = 0.03
        self.psi = 0.0
        self.s = 0.0
        self.yaw_deg = 0.0
        self.speed = 0.0
        self.steer = 0.0
        self.t_last = None
        self.obstacle_at = obstacle_at
        self.obstacle_lat = 0.05
        self.max_abs_e = 0.0
        self.min_obstacle_gap = float('inf')
        self.collided = False
        self.depth = depth              # 깊이 카메라도 흉내 냄 (바닥·벽·장애물을 광선 추적)
        self._dep_id = 0
        self._dep_t = 0.0
        self._dep_img = None
        self._dep_on = True
        self.webcam = webcam            # 먼 거리 웹캠 영상도 그림 (WEBCAM_* 설치값으로 원근 투영)
        self._web_on = True
        self._web_id = 0
        self._web_t = 0.0
        self._web_img = None
        self.wx = self.wy = 0.0         # 평면 위치 (m, 동쪽·북쪽) — 시뮬레이터 GPS 용
        self.gps = None
        if getattr(cfg, 'USE_GPS', False):
            from gps import SimGPS
            self.gps = SimGPS(cfg, self._gps_pose)

    # 도로 곡률: 직선 -> 우곡선 -> 직선 -> 좌곡선 반복
    def curvature(self, s):
        phase = (s % 12.0)
        if phase < 3:
            return 0.0
        if phase < 6:
            return 0.9
        if phase < 9:
            return 0.0
        return -0.9

    def _step(self):
        now = time.time()
        if self.t_last is None:
            self.t_last = now
            return
        dt = min(now - self.t_last, 0.2)
        self.t_last = now
        v = self.speed * self.SPEED_SCALE
        if self.obstacle_at is not None and v > 0:
            gap = self._obstacle_gap()
            if gap is not None and gap >= 0 and gap - v * dt <= 0.02:
                self.collided = True
                v = 0.0
        k_car = self.steer * self.MAX_CURV
        self.psi += v * (k_car - self.curvature(self.s)) * dt
        self.e += v * math.sin(self.psi) * dt
        self.s += v * math.cos(self.psi) * dt
        self.yaw_deg = (self.yaw_deg + math.degrees(v * k_car * dt)) % 360.0
        h = math.radians(self.yaw_deg)       # 북=0°, 시계 방향
        self.wx += v * math.sin(h) * dt
        self.wy += v * math.cos(h) * dt
        self.max_abs_e = max(self.max_abs_e, abs(self.e))

    def _obstacle_gap(self):
        if self.obstacle_at is None:
            return None
        gap = self.obstacle_at - self.s
        if gap < -0.3:
            return None
        if abs(self.e - self.obstacle_lat) > 0.15:     # 옆으로 비켜 있으면 부딪히지 않음
            return None
        self.min_obstacle_gap = min(self.min_obstacle_gap, gap)
        return gap

    # ---------------------------------------------------------------- 센서
    def frame(self):
        self._step()
        W, H = self.cfg.CAM_W, self.cfg.CAM_H
        img = np.full((H, W, 3), 60, np.uint8)
        img[:, :] += self.rng.randint(0, 15, (H, W, 1)).astype(np.uint8)
        horizon = int(0.2 * H)
        sc = W / 300.0              # 원래 300x300 기준으로 만든 그림을 영상 크기에 맞춤
        k = self.curvature(self.s)
        for y in range(horizon + 1, H):
            # 화면 아래(y=H)가 0.15m 앞, 지평선에 가까울수록 멀어짐
            r = (H - y) / float(H - horizon)
            d = 0.15 + 2.0 * r * r
            px_per_m = 330.0 * sc * (0.25 + 0.75 * (y - horizon) / float(H - horizon))
            center = -self.e - self.psi * d + 0.5 * k * d * d
            for side in ((-1, 0, 1) if self.center_line else (-1, 1)):
                x = W / 2.0 + (center + side * self.LANE_HALF) * px_per_m
                half = max(1, int(0.012 * px_per_m))
                x0, x1 = int(x) - half, int(x) + half
                if x1 >= 0 and x0 < W:
                    img[y, max(0, x0):min(W, x1)] = (235, 235, 235)
        gap = self._obstacle_gap()
        if gap is not None and 0 < gap < 2.0:
            size = int(_clip(60 * sc / (gap + 0.2), 8, 200 * sc))
            cx = int(W / 2 + (self.obstacle_lat - self.e) * 300 * sc)
            cv2.rectangle(img, (cx - size // 2, H - 40 - size), (cx + size // 2, H - 40), (30, 30, 200), -1)
        if self.laser_at is not None:
            d = self.laser_at - self.s
            if 0.16 <= d <= 2.15:
                r = math.sqrt((d - 0.15) / 2.0)
                y = int(H - r * (H - horizon))
                px_per_m = 330.0 * sc * (0.25 + 0.75 * (y - horizon) / float(H - horizon))
                center = -self.e - self.psi * d + 0.5 * k * d * d
                x = int(W / 2.0 + (center + self.laser_lat) * px_per_m)
                cv2.circle(img, (x, y), 4, (60, 255, 60), -1)       # 녹색 점 + 포화된 흰 중심
                cv2.circle(img, (x, y), 1, (255, 255, 255), -1)
        return img

    def camera_name(self):
        return 'sim'

    def camera_enable(self, on):
        pass

    # ---------------------------------------------------------------- GPS (시뮬레이션)
    def _gps_pose(self):
        self._step()
        return self.wx, self.wy, self.speed * self.SPEED_SCALE, self.yaw_deg

    def has_gps(self):
        return self.gps is not None

    def gps_enable(self, on):
        if self.gps is not None:
            self.gps.enable(on)

    def gps_fix(self):
        return self.gps.latest() if self.gps is not None else None

    def gps_track(self):
        return self.gps.track() if self.gps is not None else []

    def gps_clear(self):
        if self.gps is not None:
            self.gps.clear_track()

    # ---------------------------------------------------------------- 깊이 카메라 (시뮬레이션, --sim-depth)
    def has_depthcam(self):
        return bool(self.depth)

    def depthcam_enable(self, on):
        self._dep_on = bool(on)

    def depthcam_frame(self):
        if not self.depth or not self._dep_on:
            return self._dep_id, None, None
        now = time.time()
        if now - self._dep_t >= 1.0 / 15:
            self._dep_t = now
            self._dep_id += 1
            self._dep_img = self._render_depth()
        return self._dep_id, None, self._dep_img

    def _render_depth(self):
        """바닥·좌우 벽·장애물 상자까지의 깊이(mm)를 광선 추적 (도로는 가까이에서 직선으로 근사)."""
        self._step()
        c = self.cfg
        W, H = c.DEPTH_W, c.DEPTH_H
        if getattr(self, '_dep_ab', None) is None:
            fx = (W / 2.0) / math.tan(math.radians(c.DEPTH_HFOV_DEG) / 2.0)
            fy = (H / 2.0) / math.tan(math.radians(c.DEPTH_VFOV_DEG) / 2.0)
            vs, us = np.mgrid[0:H, 0:W]
            self._dep_ab = ((us - W / 2.0) / fx, (vs - H / 2.0) / fy)
        a, b = self._dep_ab
        h = c.DEPTH_CAM_HEIGHT_CM / 100.0
        cam_x = (c.DEPTH_CAM_X_CM - c.LIDAR_OFFSET_CM) / 100.0      # 앞 범퍼(s) 기준
        sp, cp = math.sin(self.psi), math.cos(self.psi)
        dX, dY = cp - a * sp, sp + a * cp                           # z=1 당 도로 방향 이동
        t = np.full(a.shape, np.inf)
        with np.errstate(divide='ignore', invalid='ignore'):
            tf = np.where(b > 1e-4, h / b, np.inf)                  # 바닥
            t = np.minimum(t, tf)
            if self.walls:
                for side in (-1, 1):
                    tw = (side * self.walls - self.e) / dY
                    zup = h - b * tw
                    tw = np.where((tw > 0) & (zup >= 0) & (zup <= 0.30), tw, np.inf)
                    t = np.minimum(t, tw)
            gap = self._obstacle_gap() if self.obstacle_at is not None else None
            if self.obstacle_at is not None:
                gx = self.obstacle_at - self.s - cam_x
                lo = np.array([gx, self.obstacle_lat - 0.08 - self.e, 0.0])
                hi = np.array([gx + 0.10, self.obstacle_lat + 0.08 - self.e, 0.15])
                t0 = np.zeros(a.shape)
                t1 = np.full(a.shape, np.inf)
                for d, o, l, u in ((dX, 0.0, lo[0], hi[0]), (dY, 0.0, lo[1], hi[1]), (-b, h, lo[2], hi[2])):
                    ta, tb = (l - o) / d, (u - o) / d
                    t0 = np.maximum(t0, np.minimum(ta, tb))
                    t1 = np.minimum(t1, np.maximum(ta, tb))
                tb_ = np.where((t1 >= t0) & (t1 > 0), t0, np.inf)
                t = np.minimum(t, tb_)
        z = np.where((t > 0.45) & (t < 8.0), t * 1000.0, 0)       # D455: 45 cm 보다 가까우면 측정 불가
        return z.astype(np.uint16)

    # ---------------------------------------------------------------- 먼 거리 웹캠 (시뮬레이션)
    def has_webcam(self):
        return bool(self.webcam)

    def webcam_enable(self, on):
        self._web_on = bool(on)

    def webcam_frame(self):
        if not self.webcam or not self._web_on:
            return self._web_id, None
        now = time.time()
        if now - self._web_t < 1.0 / 25:          # 25 fps 를 넘지 않게 (같은 번호 = 새 프레임 아님)
            return self._web_id, self._web_img
        self._web_t = now
        self._web_id += 1
        self._web_img = self._render_webcam()
        return self._web_id, self._web_img

    def _render_webcam(self):
        """차선 좌표계의 바닥 선들을 웹캠 위치·각도로 원근 투영해서 그림."""
        from far_view import WebcamGeom
        self._step()
        c = self.cfg
        W, H = c.WEBCAM_W, c.WEBCAM_H
        g = WebcamGeom(c, W, H)
        img = np.full((H, W, 3), 225, np.uint8)                   # 벽
        horizon = g.row_of(50.0)
        hv = int(_clip(horizon if horizon is not None else H / 2, 0, H))
        img[hv:] = (95, 105, 115)                                  # 바닥
        img[hv:] += self.rng.randint(0, 12, (H - hv, W, 1)).astype(np.uint8)
        cam_ahead = (c.WEBCAM_X_CM - c.LIDAR_OFFSET_CM) / 100.0   # 앞 범퍼(차 위치 s) 기준 웹캠 위치
        # 앞쪽 도로 중심선의 가로 위치: 각도·곡률을 거리를 따라 적분 (앞으로 올 곡선이 보이도록)
        ds = 0.05
        d_list, lat_list = [], []
        lat, ang = -self.e, -self.psi
        d = 0.0
        while d < 6.0:
            d_list.append(d)
            lat_list.append(lat)
            ang += self.curvature(self.s + d) * ds
            lat += math.sin(ang) * ds
            d += ds
        sides = (-1, 0, 1) if self.center_line else (-1, 1)
        half_w = c.LINE_WIDTH_M / 2.0
        for side in sides:
            for i in range(len(d_list) - 1):
                x0, x1 = d_list[i] - cam_ahead, d_list[i + 1] - cam_ahead
                if x0 < 0.15:
                    continue
                y0 = lat_list[i] + side * self.LANE_HALF
                y1 = lat_list[i + 1] + side * self.LANE_HALF
                quad = [g.project(x0, y0 - half_w), g.project(x0, y0 + half_w),
                        g.project(x1, y1 + half_w), g.project(x1, y1 - half_w)]
                if any(p is None for p in quad):
                    continue
                cv2.fillConvexPoly(img, np.array([[int(round(u)), int(round(v))] for u, v in quad], np.int32),
                                   (235, 235, 235))
        gap = self._obstacle_gap()
        if gap is not None and 0.1 < gap < 5.0:
            x = gap - cam_ahead
            yl = self.obstacle_lat - self.e
            a, b = g.project(x, yl - 0.08, 0.15), g.project(x, yl + 0.08, 0.0)
            if a is not None and b is not None:
                cv2.rectangle(img, (int(a[0]), int(a[1])), (int(b[0]), int(b[1])), (30, 30, 200), -1)
        return img

    def ultrasonic(self):
        gap = self._obstacle_gap()
        front = self.cfg.ULTRA_MAX
        if gap is not None and gap >= 0 and abs(self.e - self.obstacle_lat) < 0.10:
            front = _clip(gap * 100.0, self.cfg.ULTRA_MIN, self.cfg.ULTRA_MAX)
        return front, self.cfg.ULTRA_MAX

    def has_lidar(self):
        return self.cfg.USE_LIDAR

    def lidar_motor(self, on):
        pass

    def lidar_scan(self):
        if not self.cfg.USE_LIDAR:
            return None
        time.sleep(0.05)
        pts = []
        gap = self.obstacle_at - self.s if self.obstacle_at is not None else None
        for i in range(360):
            deg = i + 0.5
            dist = 3000.0
            # 장애물: 차량 기준 전방 gap, 횡방향 (obstacle_lat - e), 폭 0.16m
            if gap is not None and -0.1 < gap < 3.0:
                ang = math.radians(deg if self.cfg.LIDAR_CLOCKWISE else -deg)
                fx, fy = math.cos(ang), math.sin(ang)      # fy + = 오른쪽
                lat = self.obstacle_lat - self.e
                lidar_gap = gap + self.cfg.LIDAR_OFFSET_CM / 100.0
                if fx > 0.05:
                    t = lidar_gap / fx
                    if abs(fy * t - lat) < 0.08:
                        dist = min(dist, t * 1000.0)
            if self.walls:
                ang = math.radians(deg if self.cfg.LIDAR_CLOCKWISE else -deg)
                fy_lane = math.sin(ang + self.psi)                 # 차선 기준 가로 방향 (+ 오른쪽)
                if fy_lane > 0.02:
                    dist = min(dist, (self.walls - self.e) / fy_lane * 1000.0)
                elif fy_lane < -0.02:
                    dist = min(dist, (self.walls + self.e) / -fy_lane * 1000.0)
            pts.append((deg, dist, 47.0))
        return pts

    def yaw(self):
        self._step()
        return self.yaw_deg

    def light(self):
        return 800.0

    def battery(self):
        return 12.3

    # ---------------------------------------------------------------- 구동
    def drive(self, speed, steer):
        self._step()                    # 이전 명령으로 움직인 만큼 먼저 반영
        self.speed = _clip(speed, -99, 99)
        self.steer = _clip(steer, -1.0, 1.0)

    def stop(self):
        self.speed = 0.0

    def lamp(self, front, rear):
        pass

    def beep(self):
        print('[sim] beep!')

    def close(self):
        self.stop()

    def report(self):
        gap = self.min_obstacle_gap
        return ('주행거리 %.1fm, 최대 차선이탈 %.2fm(차선 반폭 %.2fm), 장애물 최소간격 %s, 충돌 %s'
                % (self.s, self.max_abs_e, self.LANE_HALF,
                   '%.2fm' % gap if gap != float('inf') else '-', '예' if self.collided else '아니오'))
