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


class RealCar(object):
    def __init__(self, cfg):
        from pop import Pilot, Camera   # Jetson(AutoCar)에만 설치되어 있음

        self.cfg = cfg
        self.car = Pilot.AutoCar()
        # 매뉴얼 3장 setSensorStatus: 필요한 센서값을 MCU 에서 받아오도록 설정
        self.car.setSensorStatus(ultrasonic=1, axis9=1, euler=1, battery=1, cds=1)
        self.cam = Camera(cfg.CAM_W, cfg.CAM_H)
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

    # ---------------------------------------------------------------- 센서
    def frame(self):
        img = self.cam.value
        return None if img is None else img.copy()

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

    def __init__(self, cfg, obstacle_at=None, seed=0, center_line=False, laser_at=None, walls=None):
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
        horizon = 60
        k = self.curvature(self.s)
        for y in range(horizon + 1, H):
            # 화면 아래(y=H)가 0.15m 앞, 지평선에 가까울수록 멀어짐
            r = (H - y) / float(H - horizon)
            d = 0.15 + 2.0 * r * r
            px_per_m = 330.0 * (0.25 + 0.75 * (y - horizon) / float(H - horizon))
            center = -self.e - self.psi * d + 0.5 * k * d * d
            for side in ((-1, 0, 1) if self.center_line else (-1, 1)):
                x = W / 2.0 + (center + side * self.LANE_HALF) * px_per_m
                half = max(1, int(0.012 * px_per_m))
                x0, x1 = int(x) - half, int(x) + half
                if x1 >= 0 and x0 < W:
                    img[y, max(0, x0):min(W, x1)] = (235, 235, 235)
        gap = self._obstacle_gap()
        if gap is not None and 0 < gap < 2.0:
            size = int(_clip(60 / (gap + 0.2), 8, 200))
            cx = int(W / 2 + (self.obstacle_lat - self.e) * 300)
            cv2.rectangle(img, (cx - size // 2, H - 40 - size), (cx + size // 2, H - 40), (30, 30, 200), -1)
        if self.laser_at is not None:
            d = self.laser_at - self.s
            if 0.16 <= d <= 2.15:
                r = math.sqrt((d - 0.15) / 2.0)
                y = int(H - r * (H - horizon))
                px_per_m = 330.0 * (0.25 + 0.75 * (y - horizon) / float(H - horizon))
                center = -self.e - self.psi * d + 0.5 * k * d * d
                x = int(W / 2.0 + (center + self.laser_lat) * px_per_m)
                cv2.circle(img, (x, y), 4, (60, 255, 60), -1)       # 녹색 점 + 포화된 흰 중심
                cv2.circle(img, (x, y), 1, (255, 255, 255), -1)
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
