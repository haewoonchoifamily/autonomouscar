# -*- coding: utf-8 -*-
"""
먼 거리 주행용 웹캠 (USB, /dev/video1, 640x480).

차 앞쪽 낮은 곳에서 거의 수평으로 멀리 보는 웹캠으로 1.2~4 m 앞의 가운데 기준선을 찾습니다.
가까운 곳(0~1 m)은 기존 CSI 카메라가 계속 맡고, 이 모듈은
  - 앞으로 올 곡선을 미리 보고 속도를 줄이고 (곡률이 클수록 감속)
  - 가까운 기준선을 놓쳤을 때 먼 기준선의 한 점(전방 주시점)을 향해 조향합니다 (pure pursuit).

좌표: x = 앞(m), y = 오른쪽(m). WebcamGeom 은 웹캠 바로 아래 바닥이 원점, FarLine 의 결과는 LiDAR 중심 기준.
웹캠 높이·숙인 각도·화각(config WEBCAM_*)이 실제와 맞아야 거리가 맞습니다 (지금은 추정값).
"""
import math

import cv2
import numpy as np

from controller import clip
from lane import LaneDetector


class WebcamGeom(object):
    """핀홀 카메라: 바닥 점 <-> 영상 픽셀."""

    def __init__(self, cfg, W, H):
        self.W, self.H = W, H
        self.f = (W / 2.0) / math.tan(math.radians(cfg.WEBCAM_HFOV_DEG) / 2.0)
        self.cx, self.cy = W / 2.0, H / 2.0
        self.h = cfg.WEBCAM_HEIGHT_CM / 100.0
        self.th = math.radians(cfg.WEBCAM_PITCH_DEG)

    def project(self, x, y, z=0.0):
        """(앞 x, 오른쪽 y, 높이 z) m -> (u, v) 픽셀, 카메라 뒤면 None."""
        dz = z - self.h
        zc = x * math.cos(self.th) - dz * math.sin(self.th)
        yc = -x * math.sin(self.th) - dz * math.cos(self.th)
        if zc < 0.05:
            return None
        return self.cx + self.f * y / zc, self.cy + self.f * yc / zc

    def ground(self, u, v):
        """픽셀 -> 바닥 (x, y) m. 지평선 위면 None."""
        a, b = (u - self.cx) / self.f, (v - self.cy) / self.f
        den = math.sin(self.th) + b * math.cos(self.th)
        if den <= 1e-4:
            return None
        t = self.h / den
        return t * (math.cos(self.th) - b * math.sin(self.th)), t * a

    def row_of(self, x):
        p = self.project(x, 0.0)
        return None if p is None else p[1]


class FarLine(object):
    def __init__(self, cfg):
        self.cfg = cfg
        self.masker = LaneDetector(cfg)         # LINE_COLOR(흰색/검정/에지) 마스크를 그대로 사용
        self.geom = None
        self.tracking = False
        self._start_y = None                    # 지난 프레임 시작점의 가로 위치 (다음 프레임 예상 위치)
        self._start_dir = None
        self.path = None                        # 따라간 점들 (웹캠 기준 m)
        self.result = None
        self.band = None

    def _geom(self, frame):
        H, W = frame.shape[:2]
        if self.geom is None or (self.geom.W, self.geom.H) != (W, H):
            self.geom = WebcamGeom(self.cfg, W, H)
        return self.geom

    def process(self, frame):
        """
        기준선을 찾으면 result(dict) 를, 못 찾으면 None 을 돌려줍니다.
        1) 검사 구간(1.2~4 m 에 해당하는 행들)의 선 픽셀을 모두 바닥 좌표로 바꾸고
        2) 가까운 쪽에서 선을 잡은 뒤, 선 방향으로 FAR_STEP_M 씩 따라가며 점을 이어 갑니다.
           (행마다 찾는 방식은 급한 곡선에서 선이 옆으로 누우면 놓쳐서, 바닥 좌표에서 따라감)
        """
        c = self.cfg
        g = self._geom(frame)
        v_near, v_far = g.row_of(c.FAR_NEAR_M), g.row_of(c.FAR_FAR_M)
        if v_near is None or v_far is None:
            return self._lost()
        v_near = int(min(g.H - 1, v_near))
        v_far = int(max(0, math.ceil(v_far)))
        self.band = (v_far, v_near)
        if v_near - v_far < 4:
            return self._lost()
        mask = self.masker.line_mask(frame[v_far:v_near + 1])
        vs, us = np.nonzero(mask)
        if len(vs) < 10:
            return self._lost()
        if len(vs) > 8000:                      # 너무 많으면 골고루 줄임
            k = len(vs) // 8000 + 1
            vs, us = vs[::k], us[::k]
        a = (us - g.cx) / g.f
        b = (vs + v_far - g.cy) / g.f
        den = math.sin(g.th) + b * math.cos(g.th)
        ok = den > 1e-4
        t = g.h / den[ok]
        P = np.stack([t * (math.cos(g.th) - b[ok] * math.sin(g.th)), t * a[ok]], axis=1)

        # ---- 1) 시작점: 가까운 쪽에서 예상 위치(지난 프레임, 처음이면 정면)에 가장 가까운 선
        x_lo = max(c.FAR_NEAR_M, float(P[:, 0].min()))
        near = P[(P[:, 0] >= x_lo) & (P[:, 0] < x_lo + 0.35)]
        y_want = self._start_y if (self.tracking and self._start_y is not None) else 0.0
        gate0 = c.FAR_GATE_M if self.tracking else c.FAR_ACQUIRE_M
        near = near[np.abs(near[:, 1] - y_want) < gate0]
        if len(near) == 0:
            return self._lost()
        y0 = near[np.argmin(np.abs(near[:, 1] - y_want)), 1]
        if not self.tracking and self._is_side_line(P, x_lo, y0):
            return self._lost()
        seed = near[np.abs(near[:, 1] - y0) < c.LINE_WIDTH_M * 1.5]
        p = seed.mean(axis=0)
        d = np.array([1.0, 0.0]) if self._start_dir is None or not self.tracking else self._start_dir
        path = [p]

        # ---- 2) 선을 따라가기
        step = c.FAR_STEP_M
        max_turn = math.radians(35)
        while len(path) < 80:
            q = p + d * step
            rel = P - q
            nrm = np.array([-d[1], d[0]])
            along, lat = rel @ d, rel @ nrm
            sel = (np.abs(along) < step * 0.6) & (np.abs(lat) < c.FAR_GATE_M * 0.5)
            if sel.sum() < 2:
                break
            newp = q + nrm * float(np.median(lat[sel]))
            nd = newp - p
            nd /= max(1e-6, np.linalg.norm(nd))
            ang = math.atan2(d[0] * nd[1] - d[1] * nd[0], float(d @ nd))   # 한 걸음 회전 제한
            ang = clip(ang, -max_turn, max_turn)
            ca, sa = math.cos(ang), math.sin(ang)
            d = np.array([d[0] * ca - d[1] * sa, d[0] * sa + d[1] * ca])
            p = newp
            path.append(p)
            if p[0] > c.FAR_FAR_M + 0.2 or p[0] < 0.3 or abs(p[1]) > 3.0:
                break
        if len(path) < c.FAR_MIN_POINTS:
            return self._lost()

        path = np.array(path)
        seg = np.diff(path, axis=0)
        s_len = np.hypot(seg[:, 0], seg[:, 1])
        heads = np.arctan2(seg[:, 1], seg[:, 0])                 # + 면 오른쪽
        arc = float(s_len.sum())
        n = max(1, len(heads) // 3)
        curv = (float(np.mean(heads[-n:])) - float(np.mean(heads[:n]))) / max(0.2, arc * (1 - 1.0 / 3))
        self.tracking = True
        self._start_y = float(path[0, 1])
        self._start_dir = np.array([math.cos(heads[0]), math.sin(heads[0])])
        # 전방 주시점: 웹캠에서 FAR_LOOKAHEAD_M 떨어진 첫 점 (없으면 마지막 점)
        dist = np.hypot(path[:, 0], path[:, 1])
        idx = int(np.argmax(dist >= c.FAR_LOOKAHEAD_M)) if (dist >= c.FAR_LOOKAHEAD_M).any() else len(path) - 1
        off = c.WEBCAM_X_CM / 100.0                 # 웹캠 -> LiDAR 중심 기준
        expected = max(1.0, (c.FAR_FAR_M - c.FAR_NEAR_M) / step)
        self.path = path
        self.result = {
            'points': [[round(float(x) + off, 3), round(float(y), 3)] for x, y in path],
            'lookahead': [round(float(path[idx, 0]) + off, 3), round(float(path[idx, 1]), 3)],
            'heading_deg': round(math.degrees(float(heads[0])), 1),
            'curvature': round(curv, 3),            # 1/m, + 면 오른쪽으로 휨
            'range': [round(float(path[:, 0].min()) + off, 2), round(float(path[:, 0].max()) + off, 2)],
            'length': round(arc, 2),
            'confidence': round(min(1.0, len(path) / expected), 2),
        }
        return self.result

    def _is_side_line(self, P, x_lo, y0):
        """처음 잡을 때: 고른 선의 한쪽에만 다른 선이 있으면 좌/우 차선 (가운데 기준선이 아님).
        가운데 선이면 다른 선이 없거나 양쪽에 다 있음 (lane.LineFollower 와 같은 판단)."""
        band = P[(P[:, 0] >= x_lo) & (P[:, 0] < x_lo + 0.35) & (np.abs(P[:, 1] - y0) < 0.6)]
        ys = np.sort(band[:, 1])
        if len(ys) == 0:
            return False
        cuts = np.flatnonzero(np.diff(ys) > 0.05)
        centers = [float(np.mean(g)) for g in np.split(ys, cuts + 1)]
        left = any(cy < y0 - 0.08 for cy in centers)
        right = any(cy > y0 + 0.08 for cy in centers)
        return left != right

    def _lost(self):
        self.tracking = False
        self._start_y = self._start_dir = None
        self.path = None
        self.result = None
        return None

    def pursuit_steer(self):
        """먼 기준선의 전방 주시점으로 가는 조향 (-1~1, pure pursuit)."""
        c = self.cfg
        if self.result is None:
            return None
        xl, yl = self.result['lookahead']
        xr = xl - c.REAR_AXLE_X_CM / 100.0          # 뒤축 기준
        k = 2.0 * yl / (xr * xr + yl * yl)
        return clip(math.degrees(math.atan(k * c.WHEELBASE_CM / 100.0)) / c.MAX_STEER_DEG, -1.0, 1.0)

    def curve_steer(self):
        """먼 곡선의 곡률을 따라 돌 때 필요한 조향 (앞먹임용)."""
        c = self.cfg
        if self.result is None:
            return 0.0
        k = self.result['curvature']
        return clip(math.degrees(math.atan(k * c.WHEELBASE_CM / 100.0)) / c.MAX_STEER_DEG, -1.0, 1.0)

    def speed_factor(self):
        """곡률이 클수록 미리 감속 (1 = 그대로)."""
        c = self.cfg
        if self.result is None:
            return 1.0
        k = max(0.0, abs(self.result['curvature']) - c.FAR_CURVE_MIN)      # 거의 직선이면 감속 안 함
        return clip(1.0 - c.FAR_CURVE_SLOW * k, c.FAR_MIN_SPEED_FACTOR, 1.0)

    def draw(self, frame, text=None):
        """웹캠 영상에 검출 구간·점·곡선·주시점을 그림."""
        out = frame.copy()
        W = out.shape[1]
        if self.band is not None:
            for v in self.band:
                cv2.line(out, (0, v), (W - 1, v), (0, 200, 255), 1)
        g = self.geom
        r = self.result
        if g is not None and r is not None:
            off = self.cfg.WEBCAM_X_CM / 100.0
            curve = []
            for x, y in r['points']:
                p = g.project(x - off, y)
                if p is not None:
                    curve.append((int(p[0]), int(p[1])))
            if len(curve) >= 2:
                cv2.polylines(out, [np.array(curve, np.int32)], False, (40, 40, 255), 2)
            for q in curve:
                cv2.circle(out, q, 2, (60, 255, 60), -1)
            p = g.project(r['lookahead'][0] - off, r['lookahead'][1])
            if p is not None:
                cv2.circle(out, (int(p[0]), int(p[1])), 7, (255, 80, 40), 2)
        if text:
            cv2.putText(out, text, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(out, text, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
        return out
