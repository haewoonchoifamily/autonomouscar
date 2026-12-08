# -*- coding: utf-8 -*-
"""
원격 조종 보조 주행 (teleop.py 의 '자동 주행'·'레이저 추적' 모드).

LineFollower   : 카메라로 가운데 기준선을 찾아 따라가는 조향 (lane.py 의 center_line 방식)
LaserDetector  : 532nm 녹색 레이저 포인터 점을 영상에서 찾고, 도착 여부를 판단
center_steer   : LiDAR 좌우 벽까지의 거리가 같아지도록 하는 조향 (통로 가운데로 주행)
draw_overlay   : 분석 결과를 카메라 영상 위에 그림

조향 값은 모두 -1(왼쪽) ~ 1(오른쪽) 입니다.
"""
import copy
import math
import time

import cv2
import numpy as np

from controller import clip
from lane import LaneDetector


# ---------------------------------------------------------------------- 기준선
class LineFollower(object):
    def __init__(self, cfg):
        self.cfg = cfg
        line_cfg = copy.copy(cfg)
        line_cfg.LANE_MODE = 'center_line'          # 한 줄짜리 가운데 선
        self.detector = LaneDetector(line_cfg)
        self.result = None
        self.tracking = False

    def process(self, frame):
        r = self.detector.process(frame)
        ok = r.confidence >= self.cfg.LINE_MIN_CONF
        # 처음 잡을 때는 화면 가운데 근처의 선만 인정 (좌우 차선을 기준선으로 착각하지 않도록).
        # 한 번 잡은 뒤에는 곡선에서 옆으로 가도 계속 따라감
        if ok and not self.tracking and (abs(r.offset) > self.cfg.LINE_ACQUIRE_OFFSET or self._is_side_line(r)):
            ok = False
            self.detector.last_center = None
        self.tracking = ok
        self.result = r
        return r

    def _is_side_line(self, r):
        """고른 선의 한쪽에만 다른 선이 있으면 좌/우 차선 중 하나 (가운데 기준선이 아님).
        가운데 선만 있으면 다른 선이 없고, 좌우 차선과 함께 있으면 양쪽에 선이 있음."""
        if r.debug is None:
            return False
        mask, marks, _ = r.debug
        side = checked = 0
        for x, y, _ in marks[:4]:                   # 아래쪽(가까운) 행 몇 개만
            runs = self.detector._runs(mask[int(y)])
            left = any(u < x - 4 for u in runs)
            right = any(u > x + 4 for u in runs)
            checked += 1
            side += left != right
        return checked > 0 and side * 2 > checked

    def found(self):
        return self.result is not None and self.tracking

    def steer(self):
        r = self.result
        return clip(self.cfg.KP * r.offset + self.cfg.K_HEADING * r.heading, -1.0, 1.0)


# ---------------------------------------------------------------------- 레이저 점 (532nm)
class LaserDetector(object):
    """
    532nm 레이저 점은 카메라에서 '아주 밝은 녹색' 으로 보이고, 가운데가 포화되어 흰색에 가깝습니다.
    녹색 픽셀(G 가 R·B 보다 확실히 큼) + 그 바로 옆의 포화된 흰 픽셀을 합쳐 작은 덩어리를 찾고,
    가장 밝은 덩어리를 점으로 봅니다. 큰 녹색 물체(화분·테이프)는 크기로 거릅니다.
    """

    def __init__(self, cfg):
        self.cfg = cfg
        self.hits = 0
        self.last = None            # (x_norm, y_norm, px, py, area, t)
        self.arrived = False
        self._kernel = np.ones((5, 5), np.uint8)
        self.reset()

    def reset(self):
        self.hits = 0
        self.last = None
        self.arrived = False

    def _find(self, frame):
        c = self.cfg
        # OpenCV 연산만 사용 (numpy 보다 Jetson 에서 훨씬 빠름)
        b, g, r = cv2.split(frame)
        diff = cv2.subtract(g, cv2.max(r, b))                      # 음수는 0 으로 잘림
        _, m1 = cv2.threshold(diff, c.LASER_GREEN_MARGIN - 1, 255, cv2.THRESH_BINARY)
        _, m2 = cv2.threshold(g, c.LASER_G_MIN - 1, 255, cv2.THRESH_BINARY)
        gm = cv2.bitwise_and(m1, m2)
        if cv2.countNonZero(gm) == 0:
            return None
        near = cv2.dilate(gm, self._kernel)
        _, core = cv2.threshold(cv2.min(cv2.min(r, g), b), 230, 255, cv2.THRESH_BINARY)
        mask = cv2.bitwise_or(gm, cv2.bitwise_and(core, near))
        n, labels, stats, cents = cv2.connectedComponentsWithStats(mask, connectivity=8)
        best, best_score = None, -1.0
        for i in range(1, n):
            area = stats[i, cv2.CC_STAT_AREA]
            if not (c.LASER_MIN_AREA <= area <= c.LASER_MAX_AREA):
                continue
            w, h = stats[i, cv2.CC_STAT_WIDTH], stats[i, cv2.CC_STAT_HEIGHT]
            if max(w, h) > 3 * max(1, min(w, h)) + 2:        # 가늘고 긴 것은 점이 아님
                continue
            x0, y0 = stats[i, cv2.CC_STAT_LEFT], stats[i, cv2.CC_STAT_TOP]
            patch = g[y0:y0 + h, x0:x0 + w][labels[y0:y0 + h, x0:x0 + w] == i]
            score = float(patch.max()) + float(patch.mean()) * 0.5
            if score > best_score:
                best, best_score = (cents[i][0], cents[i][1], int(area)), score
        return best

    def process(self, frame, now=None):
        """점을 찾으면 (x -1~1, y 0~1) 갱신. 반환: 지금 쓸 수 있는 점 정보 또는 None"""
        now = time.time() if now is None else now
        H, W = frame.shape[:2]
        spot = self._find(frame)
        c = self.cfg
        if spot is not None:
            px, py, area = spot
            self.hits += 1
            if self.hits >= c.LASER_CONFIRM_FRAMES:
                self.last = ((px - W / 2.0) / (W / 2.0), py / float(H), px, py, area, now)
                if self.last[1] >= c.LASER_ARRIVE_Y:
                    self.arrived = True
        else:
            self.hits = 0
            if self.last is not None and now - self.last[5] > c.LASER_HOLD_SEC:
                # 아래쪽에서 사라졌으면 차 밑으로 들어간 것 -> 도착
                if self.last[1] >= c.LASER_NEAR_Y:
                    self.arrived = True
                self.last = None
        return self.current(now)

    def current(self, now=None):
        if self.last is None:
            return None
        x, y, px, py, area, t = self.last
        return {'x': round(x, 2), 'y': round(y, 2), 'px': int(px), 'py': int(py), 'area': area,
                'fresh': (time.time() if now is None else now) - t < 0.15}

    def steer(self):
        return clip(self.cfg.K_LASER * self.last[0], -1.0, 1.0)


# ---------------------------------------------------------------------- LiDAR 중앙 유지
def side_distances(points, cfg):
    """LiDAR 점 [(각도°, cm)] -> (왼쪽 벽, 오른쪽 벽) 까지의 가로 거리 cm. 45°~135° 방향만 사용."""
    left, right = [], []
    for a, r in points:
        if r < cfg.LIDAR_MIN_RANGE_CM:
            continue
        if 45 <= abs(a) <= 135:
            lateral = r * math.sin(math.radians(abs(a)))
            (right if a > 0 else left).append(lateral)

    def robust(v):
        if not v:
            return None
        v = sorted(v)
        return v[min(2, len(v) - 1)]
    return robust(left), robust(right)


def center_steer(points, cfg):
    """(조향 또는 None, 설명). 양쪽 벽이 다 가까우면 가운데로, 한쪽만 가까우면 그 벽에서 멀어지게."""
    left, right = side_distances(points, cfg)
    near = lambda d, lim: d is not None and d < lim
    if near(left, cfg.CENTER_RANGE_CM) and near(right, cfg.CENTER_RANGE_CM):
        err = (right - left) / float(right + left)             # + 면 오른쪽이 더 넓음
        return clip(cfg.K_CENTER * err, -cfg.CENTER_STEER_MAX, cfg.CENTER_STEER_MAX), left, right
    if near(left, cfg.CENTER_WALL_CM):
        return clip(cfg.K_CENTER * (1 - left / float(cfg.CENTER_WALL_CM)), 0, cfg.CENTER_STEER_MAX), left, right
    if near(right, cfg.CENTER_WALL_CM):
        return -clip(cfg.K_CENTER * (1 - right / float(cfg.CENTER_WALL_CM)), 0, cfg.CENTER_STEER_MAX), left, right
    return None, left, right


def center_error(points, cfg):
    """LiDAR 가운데 유지 오차 (-1~1, + 면 오른쪽으로 가야 함) 또는 None, 그리고 좌·우 거리."""
    left, right = side_distances(points, cfg)
    near = lambda d, lim: d is not None and d < lim
    if near(left, cfg.CENTER_RANGE_CM) and near(right, cfg.CENTER_RANGE_CM):
        return (right - left) / float(right + left), left, right
    if near(left, cfg.CENTER_WALL_CM):
        return 1 - left / float(cfg.CENTER_WALL_CM), left, right
    if near(right, cfg.CENTER_WALL_CM):
        return -(1 - right / float(cfg.CENTER_WALL_CM)), left, right
    return None, left, right


# ---------------------------------------------------------------------- 영상 표시
def draw_overlay(frame, cfg, line=None, laser=None, steer=None, text=None, mode=None):
    out = frame.copy()
    H, W = out.shape[:2]
    if line is not None and line.debug is not None:
        mask, marks, _ = line.debug
        roi = out[cfg.ROI_TOP:cfg.ROI_BOTTOM]
        tint = cv2.addWeighted(roi, 0.4, np.full_like(roi, (0, 160, 0)), 0.6, 0)
        cv2.copyTo(tint, mask, roi)                 # 선으로 본 픽셀만 녹색으로
        cv2.rectangle(out, (0, cfg.ROI_TOP), (W - 1, cfg.ROI_BOTTOM), (255, 200, 0), 1)
        for x, y, _ in marks:
            cv2.circle(out, (int(x), int(y) + cfg.ROI_TOP), 3, (0, 255, 255), -1)
        if line.confidence >= cfg.LINE_MIN_CONF:
            tx = int((line.offset + 1) / 2.0 * W)
            cv2.circle(out, (tx, (cfg.ROI_TOP + cfg.ROI_BOTTOM) // 2), 7, (0, 0, 255), 2)
    if laser is not None:
        color = (0, 255, 0) if laser.get('fresh') else (0, 180, 255)
        cv2.circle(out, (laser['px'], laser['py']), 12, color, 2)
        cv2.line(out, (laser['px'] - 18, laser['py']), (laser['px'] + 18, laser['py']), color, 1)
        cv2.line(out, (laser['px'], laser['py'] - 18), (laser['px'], laser['py'] + 18), color, 1)
    y_arrive = int(cfg.LASER_ARRIVE_Y * H)
    if mode == 'laser':
        cv2.line(out, (0, y_arrive), (W - 1, y_arrive), (0, 200, 255), 1)
    if steer is not None:                       # 아래쪽 조향 막대
        cx = W // 2
        cv2.line(out, (cx, H - 8), (int(cx + steer * (W // 2 - 10)), H - 8), (255, 120, 60), 4)
        cv2.circle(out, (cx, H - 8), 3, (255, 255, 255), -1)
    if text:            # 왼쪽 아래 (위쪽은 웹 화면의 연결 표시가 가림)
        cv2.putText(out, text, (6, H - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(out, text, (6, H - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
    return out
