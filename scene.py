# -*- coding: utf-8 -*-
"""
주행 화면용 장면: 차가 가려는 경로(화살표)와 장애물.

좌표: LiDAR 중심이 원점, x = 앞(cm), y = 오른쪽(cm). 화면(teleop_web)이 이 좌표로 그립니다.

- 경로: 지금 조향값으로 자전거 모델(뒤축 기준 원호)을 그립니다.
        조향 -1~1 -> 앞바퀴 각도 ±MAX_STEER_DEG, 회전 반지름 = WHEELBASE_CM / tan(각도).
        경로 위(차 폭 안)에 장애물이 있으면 경로는 그 앞에서 끝납니다.
- 장애물: LiDAR 점을 각도 순으로 묶어(가까운 점끼리) 상자로 만듭니다.
        길게 이어진 묶음(벽)은 상자 대신 점으로만 보입니다.
        경로 위에 있으면 거리로 등급: stop(정지 거리 안) / slow(감속 구역 안) / path / side(경로 밖).
- LiDAR 가 꺼져 있으면 초음파 전방·후방 거리로 경로 끝에 상자 하나를 둡니다.
- 카메라 투영: 지면 위 점을 카메라 영상 좌표(0~1)로 바꿔, 영상 위에 경로 화살표를 겹쳐 그립니다.
  CAM_* 값은 추정치라 차에서 맞춰야 합니다 (README).
"""
import math


def _r(v):
    return int(round(v))


class Scene(object):
    def __init__(self, cfg):
        self.cfg = cfg

    # ------------------------------------------------------------ 경로 좌표
    def _curv(self, steer):
        c = self.cfg
        d = math.radians(c.MAX_STEER_DEG) * max(-1.0, min(1.0, steer))
        return math.tan(d) / c.WHEELBASE_CM            # + = 오른쪽으로 돎

    def _pose(self, k, s):
        """뒤축에서 경로를 따라 s(cm) 간 곳의 (x, y, 방향각). s<0 은 후진."""
        x0 = self.cfg.REAR_AXLE_X_CM
        if abs(k) < 1e-6:
            return x0 + s, 0.0, 0.0
        a = k * s
        return x0 + math.sin(a) / k, (1 - math.cos(a)) / k, a

    def _path_coord(self, k, x, y):
        """점 (x, y) 의 경로 좌표 (뒤축부터 경로를 따른 거리 s, 경로 중심에서 옆으로 떨어진 거리)."""
        x0 = self.cfg.REAR_AXLE_X_CM
        if abs(k) < 1e-6:
            return x - x0, abs(y)
        R = 1.0 / k                                    # 회전 중심 (x0, R)
        dx, dy = x - x0, y - R
        lat = abs(math.hypot(dx, dy) - abs(R))
        # 뒤축(각도 0)에서 점까지 회전한 각도
        a = math.atan2(dx, -dy) if R > 0 else math.atan2(dx, dy)
        return a * abs(R), lat

    # ------------------------------------------------------------ 장면 만들기
    def build(self, steer, speed, direction, points, us_front, us_rear, gear):
        """
        steer, speed : 지금 차에 주는 값 / direction : 1(전진) -1(후진) — 멈춰 있으면 마지막 방향
        points : LiDAR [(각도°, cm)] 또는 [] / us_* : 초음파 cm 또는 None
        """
        c = self.cfg
        k = self._curv(steer)
        hw = c.CAR_WIDTH_CM / 2.0
        front, rear = float(c.LIDAR_OFFSET_CM), -float(c.LIDAR_REAR_OFFSET_CM)
        # 범퍼까지의 뒤축 기준 거리 (경로는 범퍼에서 시작)
        s_bumper = (front - c.REAR_AXLE_X_CM) if direction >= 0 else (c.REAR_AXLE_X_CM - rear)
        sign = 1 if direction >= 0 else -1
        # 급회전이면 원을 한 바퀴 돌지 않도록 반원(135°)까지만
        max_len = c.PATH_LENGTH_CM if abs(k) < 1e-6 else min(c.PATH_LENGTH_CM, 0.75 * math.pi / abs(k) - s_bumper)

        # ---- LiDAR 점 -> (x, y), 각도 순으로 묶기
        obstacles, clear = [], None
        xy = []
        for a, cm in points:
            if cm <= c.LIDAR_MIN_RANGE_CM or cm > c.SCENE_RANGE_CM:
                continue
            t = math.radians(a)
            xy.append((cm * math.cos(t), cm * math.sin(t)))
        clusters, cur = [], []
        for p in xy:
            if cur and math.hypot(p[0] - cur[-1][0], p[1] - cur[-1][1]) > c.CLUSTER_GAP_CM:
                clusters.append(cur)
                cur = []
            cur.append(p)
        if cur:
            if clusters and math.hypot(cur[-1][0] - clusters[0][0][0], cur[-1][1] - clusters[0][0][1]) <= c.CLUSTER_GAP_CM:
                clusters[0] = cur + clusters[0]       # 360° 를 한 바퀴 돌아 처음 묶음과 이어짐
            else:
                clusters.append(cur)

        for cl in clusters:
            # 경로 위에 있는 점 중 가장 가까운 것
            near = None
            for x, y in cl:
                s, lat = self._path_coord(k, x, y)
                d = sign * s - s_bumper                 # 범퍼에서 경로를 따라 잰 거리
                if lat <= hw + c.PATH_MARGIN_CM and -5 <= d <= max_len:
                    near = d if near is None else min(near, d)
            if near is not None:
                clear = near if clear is None else min(clear, near)
            xs = [p[0] for p in cl]
            ys = [p[1] for p in cl]
            size = max(max(xs) - min(xs), max(ys) - min(ys))
            if len(cl) < 2 or size > c.BOX_MAX_CM:     # 점 하나(잡음)나 긴 벽은 상자로 그리지 않음
                continue
            dist = min(math.hypot(x, y) for x, y in cl)
            obstacles.append({'x0': _r(min(xs)), 'x1': _r(max(xs)), 'y0': _r(min(ys)), 'y1': _r(max(ys)),
                              'd': _r(near if near is not None else dist),
                              'level': self._level(near)})

        # ---- LiDAR 가 없으면 초음파로 (경로 정면에 있다고 봄)
        if not points:
            us = us_front if sign > 0 else us_rear
            if us is not None and us < c.SCENE_RANGE_CM:
                clear = float(us)
                x = (front + us) if sign > 0 else (rear - us)
                obstacles.append({'x0': _r(x if sign > 0 else x - 10), 'x1': _r(x + 10 if sign > 0 else x),
                                  'y0': -_r(hw), 'y1': _r(hw), 'd': _r(us), 'level': self._level(us),
                                  'ultra': True})

        obstacles.sort(key=lambda o: o['d'])
        obstacles = obstacles[:c.SCENE_MAX_BOXES]

        # ---- 경로 (범퍼부터, 장애물이 있으면 그 앞까지)
        length = max_len if clear is None else max(0.0, min(max_len, clear))
        path = []
        n = max(2, int(length / 10) + 1)
        for i in range(n):
            s = sign * (s_bumper + length * i / (n - 1))
            x, y, h = self._pose(k, s)
            path.append([_r(x), _r(y), round(h, 3)])
        cam = self.project_path(path, hw) if sign > 0 else None
        return {
            'path': path, 'dir': sign, 'moving': speed != 0, 'parked': gear != 'D',
            'half_width': _r(hw), 'clear': None if clear is None else _r(clear),
            'clear_level': self._level(clear),
            'obstacles': obstacles,
            'car': {'front': _r(front), 'rear': _r(rear), 'half_width': _r(hw)},
            'cam': cam,
        }

    def _level(self, d):
        c = self.cfg
        if d is None:
            return 'side'
        if d < c.STOP_DIST:
            return 'stop'
        if d < c.SLOW_ZONE_CM:
            return 'slow'
        return 'path'

    # ------------------------------------------------------------ 카메라 영상 위로
    def project(self, x, y, z=0.0):
        """지면 점 (x, y, 높이 z) -> 영상 좌표 (u, v) 0~1. 카메라 뒤면 None."""
        c = self.cfg
        th = math.radians(c.CAM_PITCH_DEG)
        dx, dy, dz = x - c.CAM_X_CM, y, z - c.CAM_HEIGHT_CM
        zc = dx * math.cos(th) - dz * math.sin(th)     # 카메라 앞쪽
        yc = -dx * math.sin(th) - dz * math.cos(th)    # 영상 아래쪽
        if zc < 1.0:
            return None
        f = 0.5 / math.tan(math.radians(c.CAM_HFOV_DEG) / 2.0)
        aspect = float(c.CAM_W) / c.CAM_H                # 세로 좌표는 영상 높이 기준 (16:9 RealSense 등)
        return round(0.5 + f * dy / zc, 4), round(0.5 + f * aspect * yc / zc, 4)

    def project_path(self, path, hw):
        """경로 좌·우 가장자리를 영상 좌표로 [[u,v], ...] (화면 밖으로 너무 멀리 가는 점은 뺌)."""
        left, right = [], []
        for x, y, h in path:
            nx, ny = -math.sin(h), math.cos(h)          # 오른쪽 방향
            pl = self.project(x - nx * hw, y - ny * hw)
            pr = self.project(x + nx * hw, y + ny * hw)
            if pl is None or pr is None or pl[1] < -0.2 or pr[1] < -0.2:
                break
            left.append(pl)
            right.append(pr)
        return {'left': left, 'right': right} if len(left) >= 2 else None
