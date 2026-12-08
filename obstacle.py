# -*- coding: utf-8 -*-
"""
장애물 인지: LiDAR 섹터 분석 + 초음파 + 센서 퓨전 (매뉴얼 7장, 12장).

LidarMonitor   : 별도 스레드에서 LiDAR 1회전 스캔을 계속 읽어 전방/좌/우 최소거리를 계산
                 (getVectors() 는 한 바퀴 도는 동안 블로킹되므로 주행 루프와 분리)
DistanceFusion : 전방 LiDAR 거리와 전방 초음파 거리를 칼만 필터로 융합
"""
import math
import threading
import time

import numpy as np


class LidarSectors(object):
    __slots__ = ('front', 'obstacle_y', 'left', 'right', 'stamp', 'rear')

    def __init__(self, front, obstacle_y, left, right, stamp, rear=None):
        self.front = front              # cm, 범퍼 기준 주행 통로 거리. 점이 없으면 None
        self.obstacle_y = obstacle_y    # 전방 가까운 장애물 점들의 평균 횡위치 cm (+ 오른쪽)
        self.left = left                # 좌/우 섹터 최소거리 cm
        self.right = right
        self.stamp = stamp
        self.rear = rear                # cm, 뒤 범퍼 기준 후방 통로 거리


def _robust_min(values):
    """한두 점 튀는 값(먼지·반사)을 무시하기 위해 세 번째로 작은 값을 사용"""
    if len(values) == 0:
        return None
    v = np.sort(np.asarray(values, np.float32))
    return float(v[min(2, len(v) - 1)])


def analyze_scan(vectors, cfg):
    """
    [(deg, mm, quality)] -> LidarSectors. 0° 가 차량 정면 (매뉴얼: degree<=60 or >=300 이 전방).

    front 는 매뉴얼의 ±30° 부채꼴 대신 '차가 지나갈 통로'(폭 2*LIDAR_CORRIDOR_CM) 안의
    가장 가까운 점까지의 전방 거리입니다. 부채꼴은 멀어질수록 넓어져서 길옆 물체에도
    멈추게 되기 때문입니다. obstacle_y 는 장애물이 통로의 어느 쪽에 치우쳤는지 알려 줍니다.
    """
    front, near_y, left, right, rear = [], [], [], [], []
    min_range = getattr(cfg, 'LIDAR_MIN_RANGE_CM', 0)
    rear_offset = getattr(cfg, 'LIDAR_REAR_OFFSET_CM', 0)
    for deg, dist, quality in vectors:
        if dist <= 0 or quality <= 0:
            continue
        # -180 ~ 180, + 가 오른쪽이 되도록 정규화
        a = ((deg + 180.0) % 360.0) - 180.0
        if not cfg.LIDAR_CLOCKWISE:
            a = -a
        r = dist / 10.0                                  # LiDAR 중심 기준 cm
        if r < min_range:                                # 차체에 맞은 반사
            continue
        x, y = r * math.cos(math.radians(a)), r * math.sin(math.radians(a))
        if x > 0 and abs(y) <= cfg.LIDAR_CORRIDOR_CM:
            front.append(x - cfg.LIDAR_OFFSET_CM)
        if x < 0 and abs(y) <= cfg.LIDAR_CORRIDOR_CM:
            rear.append(-x - rear_offset)
        if x > 0 and x - cfg.LIDAR_OFFSET_CM < 2 * cfg.SLOW_DIST and abs(y) <= 2 * cfg.LIDAR_CORRIDOR_CM:
            near_y.append(y)
        cm = r - cfg.LIDAR_OFFSET_CM
        if cfg.LIDAR_SIDE_FROM < a <= cfg.LIDAR_SIDE_TO:
            right.append(cm)
        elif -cfg.LIDAR_SIDE_TO <= a < -cfg.LIDAR_SIDE_FROM:
            left.append(cm)
    obstacle_y = float(np.mean(near_y)) if near_y else None
    return LidarSectors(_robust_min(front), obstacle_y, _robust_min(left), _robust_min(right), time.time(),
                        rear=_robust_min(rear))


def scan_points(vectors, cfg, max_points=360):
    """화면 표시용 [(각도°, cm)] — 각도는 -180~180, + 가 오른쪽, 0 이 정면 (LiDAR 중심 기준)."""
    pts = []
    for deg, dist, quality in vectors:
        if dist <= 0 or quality <= 0:
            continue
        a = ((deg + 180.0) % 360.0) - 180.0
        if not cfg.LIDAR_CLOCKWISE:
            a = -a
        pts.append((round(a, 1), int(round(dist / 10.0))))
    step = max(1, len(pts) // max_points)
    return pts[::step]


class LidarMonitor(threading.Thread):
    """
    별도 스레드에서 스캔을 계속 읽습니다. set_enabled(False) 면 모터를 멈추고 쉽니다.
    모터 켜기/끄기도 이 스레드에서만 하므로 getVectors() 도중에 모터가 멈추는 일이 없습니다.
    """

    def __init__(self, hw, cfg, enabled=True):
        threading.Thread.__init__(self)
        self.daemon = True
        self.hw = hw
        self.cfg = cfg
        self._lock = threading.Lock()
        self._latest = None
        self._points = []
        self._hz = None
        self._t_scan = None
        self._running = True
        self._enabled = enabled
        self._motor_on = True           # RealCar 는 생성할 때 모터를 켬

    def set_enabled(self, on):
        self._enabled = bool(on)

    @property
    def enabled(self):
        return self._enabled

    def run(self):
        while self._running:
            if not self._enabled:
                if self._motor_on:
                    self._set_motor(False)
                    with self._lock:
                        self._latest, self._points, self._hz, self._t_scan = None, [], None, None
                time.sleep(0.1)
                continue
            if not self._motor_on:
                self._set_motor(True)
                time.sleep(1.0)         # 회전이 안정될 때까지
            try:
                vectors = self.hw.lidar_scan()
                if vectors:
                    sectors = analyze_scan(vectors, self.cfg)
                    points = scan_points(vectors, self.cfg)
                    now = time.time()
                    with self._lock:
                        if self._t_scan is not None:
                            hz = 1.0 / max(1e-3, now - self._t_scan)
                            self._hz = hz if self._hz is None else 0.8 * self._hz + 0.2 * hz
                        self._t_scan = now
                        self._latest = sectors
                        self._points = points
            except Exception as e:
                print('[lidar] 스캔 오류: %s' % e)
                time.sleep(0.2)
            # pop 의 getVectors() 는 새 스캔을 기다리는 동안 GIL 을 쥐고 있어서, 쉬지 않고 부르면
            # 제어 루프 등 다른 스레드가 20배 가까이 느려짐 (17 -> 250 ms). 한 바퀴(약 83 ms) 정도 쉬고 부름
            time.sleep(self.cfg.LIDAR_READ_GAP_SEC)
        if self._motor_on:
            self._set_motor(False)

    def _set_motor(self, on):
        try:
            self.hw.lidar_motor(on)
        except Exception as e:
            print('[lidar] 모터 %s 실패: %s' % ('켜기' if on else '끄기', e))
        self._motor_on = on

    def snapshot(self):
        """최근 스캔 결과. 꺼져 있거나 오래되었거나 없으면 None"""
        with self._lock:
            s = self._latest
        if not self._enabled or s is None or time.time() - s.stamp > self.cfg.LIDAR_STALE_SEC:
            return None
        return s

    def view(self):
        """화면 표시용 (점 목록, 초당 스캔 수)"""
        with self._lock:
            return list(self._points), self._hz

    def stop(self):
        self._running = False


class DistanceFusion(object):
    """
    전방 거리 1차원 칼만 필터 (매뉴얼 12장 ekf() 의 Q/R 값 사용).
    매뉴얼처럼 두 측정값을 각각 갱신하되, 상태 예측은 '거리 유지' 모델로 단순화했습니다.
    두 센서 값이 크게 다르면(초음파가 비스듬한 물체를 놓치거나 LiDAR 가 낮은 물체를 못 볼 때)
    더 가까운 값을 그대로 사용합니다 -> 안전 우선.
    """

    def __init__(self, cfg):
        self.cfg = cfg
        self.x = None
        self.P = 1.0

    def _update(self, z, R):
        K = self.P / (self.P + R)
        self.x = self.x + K * (z - self.x)
        self.P = (1 - K) * self.P

    def update(self, lidar_cm, ultra_cm):
        c = self.cfg
        if ultra_cm is not None and not (c.ULTRA_MIN <= ultra_cm < c.ULTRA_MAX):
            ultra_cm = None         # 측정 범위 밖(에코 없음) -> 이번 측정은 버림
        meas = [m for m in (lidar_cm, ultra_cm) if m is not None]
        if not meas:
            self.x = None
            return None             # 전방에 감지된 물체 없음
        if len(meas) == 2 and abs(lidar_cm - ultra_cm) > c.FUSION_GATE_CM:
            self.x, self.P = min(meas), 1.0
            return self.x
        if self.x is None or abs(self.x - min(meas)) > c.FUSION_GATE_CM:
            self.x, self.P = min(meas), 1.0       # 새 물체 -> 필터 재시작
        self.P += c.FUSION_Q
        if lidar_cm is not None:
            self._update(lidar_cm, c.FUSION_R_LIDAR)
        if ultra_cm is not None:
            self._update(ultra_cm, c.FUSION_R_ULTRA)
        return self.x
