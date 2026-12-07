# -*- coding: utf-8 -*-
"""
깊이 카메라(RealSense D455f)만으로 장애물을 피해 가는 주행 ('깊이 주행' 모드).

1) 깊이 영상(mm)을 3차원 점으로 바꿉니다. 카메라 좌표: x 오른쪽, y 아래, z 앞.
2) 바닥 높이를 영상 아래쪽에서 스스로 추정하고(카메라 높이), 바닥에서 DEPTH_OBST_MIN_CM ~ DEPTH_OBST_MAX_CM
   높이의 점만 장애물로 봅니다. 그래서 바닥은 장애물이 아니고, 바닥에 놓인 낮은 물체는 장애물입니다.
3) 앞쪽 -35° ~ +35° 방향마다 차 폭만 한 통로를 그어 첫 장애물까지의 거리(여유 거리)를 잽니다.
4) 여유 거리가 길고, 정면에 가깝고, 지난번 방향과 비슷한 방향을 고릅니다 -> 그 각도가 조향 오차.
5) 고른 방향의 여유 거리로 속도를 줄이고, 어느 방향도 DEPTH_NAV_STOP_CM 이상 비어 있지 않으면 멈춥니다.
"""
import math

import cv2
import numpy as np

from controller import clip


class DepthNav(object):
    def __init__(self, cfg):
        self.cfg = cfg
        self.theta = 0.0                # 지난번에 고른 방향 (도, + 오른쪽)
        self.floor_h = None             # 추정한 카메라 높이 (m)
        self.result = None
        self._shape = None

    def _intrinsics(self, H, W):
        if self._shape != (H, W):
            c = self.cfg
            self._shape = (H, W)
            self.fx = (W / 2.0) / math.tan(math.radians(c.DEPTH_HFOV_DEG) / 2.0)
            self.fy = (H / 2.0) / math.tan(math.radians(c.DEPTH_VFOV_DEG) / 2.0)
            self.cx, self.cy = W / 2.0, H / 2.0
            step = c.DEPTH_NAV_STRIDE
            vs, us = np.mgrid[0:H:step, 0:W:step]
            self._vs, self._us = vs.ravel(), us.ravel()
            self._a = (self._us - self.cx) / self.fx          # x = a * z
            self._b = (self._vs - self.cy) / self.fy          # y = b * z
        return self.fx, self.fy

    def process(self, depth):
        """depth: uint16 mm (0 = 측정 안 됨). 결과 dict."""
        c = self.cfg
        H, W = depth.shape
        self._intrinsics(H, W)
        z = depth[self._vs, self._us].astype(np.float32) / 1000.0
        ok = (z > 0.1) & (z < c.DEPTH_NAV_RANGE_M + 1.0)
        a, b, z = self._a[ok], self._b[ok], z[ok]
        x, y = a * z, b * z                                  # y: 카메라 아래쪽 (+)

        # ---- 바닥 높이(카메라 높이) 추정: 영상 아래쪽 1/4 의 점들의 y 중앙값
        low = b > (0.5 * H / self.fy) * 0.5
        floor_pts = y[low & (z < 2.5)]
        if floor_pts.size > 100:
            h = float(np.median(floor_pts))
            if c.DEPTH_FLOOR_MIN_M < h < c.DEPTH_FLOOR_MAX_M:
                self.floor_h = h if self.floor_h is None else 0.9 * self.floor_h + 0.1 * h
        cam_h = self.floor_h if self.floor_h is not None else c.DEPTH_CAM_HEIGHT_CM / 100.0
        height = cam_h - y                                   # 바닥에서의 높이 (m)
        obst = (height > c.DEPTH_OBST_MIN_CM / 100.0) & (height < c.DEPTH_OBST_MAX_CM / 100.0)
        ox, oz = x[obst], z[obst]

        # ---- 방향별 여유 거리 (차 폭 통로)
        hw = c.CAR_WIDTH_CM / 200.0 + c.DEPTH_NAV_MARGIN_CM / 100.0
        dmax = c.DEPTH_NAV_RANGE_M
        thetas = np.arange(-c.DEPTH_DIR_MAX_DEG, c.DEPTH_DIR_MAX_DEG + 0.1, c.DEPTH_DIR_STEP_DEG)
        clear = np.full(len(thetas), dmax)
        if ox.size:
            for i, th in enumerate(np.radians(thetas)):
                along = oz * math.cos(th) + ox * math.sin(th)
                lat = -oz * math.sin(th) + ox * math.cos(th)
                hit = (np.abs(lat) < hw) & (along > 0)
                if hit.any():
                    clear[i] = min(dmax, float(along[hit].min()))
        # ---- 방향 고르기: 여유 거리 - 정면에서 벗어난 만큼 - 지난번에서 바뀐 만큼
        score = clear * 100.0 - c.DEPTH_TURN_PENALTY * np.abs(thetas) - c.DEPTH_CHANGE_PENALTY * np.abs(thetas - self.theta)
        i = int(np.argmax(score))
        self.theta = float(thetas[i])
        i0 = int(np.argmin(np.abs(thetas)))
        best_cm, front_cm = clear[i] * 100.0, clear[i0] * 100.0
        blocked = best_cm < c.DEPTH_NAV_STOP_CM
        # 주행 화면용 장애물 점 (LiDAR 형식: 각도°, cm — LiDAR 중심 기준)
        pts = []
        if ox.size:
            sel = np.linspace(0, ox.size - 1, min(ox.size, 300)).astype(int)
            off = c.DEPTH_CAM_X_CM / 100.0
            for px, pz in zip(ox[sel], oz[sel]):
                fx_, fy_ = pz + off, px
                pts.append((round(math.degrees(math.atan2(fy_, fx_)), 1), int(round(math.hypot(fx_, fy_) * 100))))
        self.result = {
            'theta': round(self.theta, 1), 'clear': int(round(best_cm)), 'front': int(round(front_cm)),
            'blocked': bool(blocked), 'floor_cm': None if self.floor_h is None else round(self.floor_h * 100, 1),
            'n_obst': int(ox.size),
            'fan': [[round(float(t), 1), int(round(float(cl) * 100))] for t, cl in zip(thetas, clear)],
        }
        self._pts = pts
        return self.result

    def scene_points(self):
        return getattr(self, '_pts', [])

    def steer_error(self):
        """고른 방향을 조향 오차(-1~1)로."""
        if self.result is None:
            return None
        return clip(self.result['theta'] / float(self.cfg.DEPTH_DIR_MAX_DEG), -1.0, 1.0)

    def speed_factor(self):
        """고른 방향이 막혀 갈수록 감속 (정지 거리 ~ 감속 구역 사이에서 0.4 ~ 1)."""
        c = self.cfg
        if self.result is None:
            return 0.0
        d = self.result['clear']
        if d <= c.DEPTH_NAV_STOP_CM:
            return 0.0
        return clip(0.4 + 0.6 * (d - c.DEPTH_NAV_STOP_CM) / float(c.SLOW_ZONE_CM - c.DEPTH_NAV_STOP_CM), 0.4, 1.0)

    def draw(self, vis):
        """깊이 색 그림 위에 방향별 여유 거리 부채꼴과 고른 방향 화살표."""
        r = self.result
        if r is None:
            return vis
        H, W = vis.shape[:2]
        ox, oy = W // 2, H - 4
        dmax = self.cfg.DEPTH_NAV_RANGE_M * 100.0
        L = H * 0.75
        for th, cl in r['fan']:
            t = math.radians(th)
            l = L * min(1.0, cl / dmax)
            col = (0, 0, 255) if cl < self.cfg.DEPTH_NAV_STOP_CM else (0, 200, 255) if cl < self.cfg.SLOW_ZONE_CM else (80, 220, 80)
            cv2.line(vis, (ox, oy), (int(ox + l * math.sin(t)), int(oy - l * math.cos(t))), col, 2)
        t = math.radians(r['theta'])
        tip = (int(ox + L * math.sin(t)), int(oy - L * math.cos(t)))
        cv2.arrowedLine(vis, (ox, oy), tip, (255, 255, 255), 3, tipLength=0.15)
        return vis
