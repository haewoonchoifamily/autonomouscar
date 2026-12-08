# -*- coding: utf-8 -*-
"""
카메라 기반 차선/트랙 인식.

LaneDetector       : OpenCV 만 사용 (매뉴얼 8장 색 공간·Canny·ROI 를 응용)
TrackModelFollower : 매뉴얼 10장에서 학습한 Track_Model.h5 (AI.Track_Follow_TF) 사용

두 클래스 모두 process(frame) -> LaneResult 를 돌려줍니다.
  offset     : 목표점의 가로 위치 -1(왼쪽 끝) ~ 1(오른쪽 끝). 0 이면 정중앙
  heading    : 차선이 기울어진 정도 (+ 이면 앞쪽 차선이 오른쪽으로 휨)
  confidence : 0~1, 차선을 찾은 정도
"""
import os

import cv2
import numpy as np


class LaneResult(object):
    __slots__ = ('offset', 'heading', 'confidence', 'debug')

    def __init__(self, offset=0.0, heading=0.0, confidence=0.0, debug=None):
        self.offset = offset
        self.heading = heading
        self.confidence = confidence
        self.debug = debug


class LaneDetector(object):
    def __init__(self, cfg):
        self.cfg = cfg
        self.width_est = None       # 행별 차선 폭(px) 추정치. 주행하면서 갱신
        self.last_center = None     # 직전 프레임 맨 아래 행의 차선 중앙

    # ---------------------------------------------------------------- 1) 차선 픽셀 마스크
    def line_mask(self, roi):
        c = self.cfg
        if c.LINE_COLOR == 'edge':
            # 매뉴얼 change(): 그레이 -> Canny -> 팽창
            gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
            blur = cv2.GaussianBlur(gray, (5, 5), 0)
            edges = cv2.Canny(blur, c.CANNY_LOW, c.CANNY_HIGH)
            return cv2.dilate(edges, np.ones((3, 3), np.uint8), iterations=2)
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        if c.LINE_COLOR == 'black':
            mask = cv2.inRange(hsv, (0, 0, 0), (180, 255, c.BLACK_V_MAX))
        else:
            mask = cv2.inRange(hsv, (0, 0, c.WHITE_V_MIN), (180, c.WHITE_S_MAX, 255))
        kernel = np.ones((3, 3), np.uint8)
        return cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

    # ---------------------------------------------------------------- 2) 한 행에서 차선 후보 찾기
    def _runs(self, row):
        """연속된 차선 픽셀 덩어리들의 중심 x 목록"""
        on = (row > 0).astype(np.int8)
        d = np.diff(np.concatenate(([0], on, [0])))
        starts = np.where(d == 1)[0]
        ends = np.where(d == -1)[0]
        centers = []
        for s, e in zip(starts, ends):
            if self.cfg.MIN_RUN_PX <= e - s <= self.cfg.MAX_RUN_PX:
                centers.append((s + e - 1) / 2.0)
        return centers

    def process(self, frame):
        c = self.cfg
        roi = frame[c.ROI_TOP:c.ROI_BOTTOM, :]
        h, w = roi.shape[:2]
        mask = self.line_mask(roi)

        rows = np.linspace(h - 3, 2, c.SCAN_ROWS).astype(int)     # 아래 -> 위
        if self.width_est is None:
            self.width_est = np.linspace(c.LANE_WIDTH_BOTTOM, c.LANE_WIDTH_TOP, c.SCAN_ROWS) * w

        ref = self.last_center if self.last_center is not None else w / 2.0
        found = []          # (행 인덱스, y, 중앙 x)
        marks = []          # 디버그 표시용 (x, y, 색)
        for i, y in enumerate(rows):
            runs = self._runs(mask[y])
            if not runs:
                continue
            if c.LANE_MODE == 'center_line':
                center = min(runs, key=lambda x: abs(x - ref))
                if abs(center - ref) > w * 0.35:
                    continue
                marks.append((center, y, (0, 255, 255)))
            else:
                left = [x for x in runs if x < ref]
                right = [x for x in runs if x >= ref]
                l = max(left) if left else None
                r = min(right) if right else None
                if l is not None and r is not None:
                    width = r - l
                    if width < 0.25 * self.width_est[i]:        # 같은 차선의 양쪽 경계를 잡은 경우
                        continue
                    self.width_est[i] = 0.9 * self.width_est[i] + 0.1 * width
                    center = (l + r) / 2.0
                elif l is not None:
                    center = l + self.width_est[i] / 2.0
                else:
                    center = r - self.width_est[i] / 2.0
                for x in (l, r):
                    if x is not None:
                        marks.append((x, y, (255, 0, 0)))
            found.append((i, y, center))
            ref = center            # 위쪽 행은 아래 행의 중앙을 기준으로 -> 곡선 추종

        confidence = len(found) / float(c.SCAN_ROWS)
        result = LaneResult(confidence=confidence)
        if found:
            idx = np.array([f[0] for f in found], np.float32)
            ys = np.array([f[1] for f in found], np.float32)
            xs = np.array([f[2] for f in found], np.float32)
            self.last_center = xs[0] if idx[0] <= 1 else self.last_center
            target_i = c.LOOKAHEAD * (c.SCAN_ROWS - 1)
            if len(found) >= 2:
                a, b = np.polyfit(ys, xs, 1)           # x = a*y + b
                target_y = rows[0] + (rows[-1] - rows[0]) * c.LOOKAHEAD
                target_x = a * target_y + b
                # 위로 갈수록(y 감소) x 가 커지면 차선이 오른쪽으로 휨 -> heading +
                result.heading = float(np.clip(-a, -2.0, 2.0))
            else:
                target_x = xs[0]
            # 목표 행에서 너무 멀리 떨어진 행만 있을 때는 신뢰도를 낮춤
            if np.min(np.abs(idx - target_i)) > c.SCAN_ROWS / 2.0:
                result.confidence *= 0.5
            result.offset = float(np.clip((target_x - w / 2.0) / (w / 2.0), -1.0, 1.0))
        else:
            self.last_center = None

        result.debug = (mask, marks, rows)
        return result

    def draw(self, frame, result):
        """디버그 영상: 차선 픽셀, 검출점, 목표점"""
        c = self.cfg
        out = frame.copy()
        if result.debug is not None:
            mask, marks, _ = result.debug
            roi = out[c.ROI_TOP:c.ROI_BOTTOM]
            roi[mask > 0] = (0, 200, 0)
            for x, y, color in marks:
                cv2.circle(out, (int(x), int(y) + c.ROI_TOP), 3, color, -1)
        cv2.rectangle(out, (0, c.ROI_TOP), (out.shape[1] - 1, c.ROI_BOTTOM), (255, 255, 0), 1)
        tx = int((result.offset + 1) / 2.0 * out.shape[1])
        cv2.circle(out, (tx, (c.ROI_TOP + c.ROI_BOTTOM) // 2), 6, (0, 0, 255), 2)
        return out


class TrackModelFollower(object):
    """
    매뉴얼 10장: pop.AI.Track_Follow (TensorFlow) 로 학습한 모델이 300x300 영상 전체에서
    목표점 (x, y) 를 예측합니다. x 는 이미 -1(왼쪽)~1(오른쪽) 이라 그대로 조향 오프셋으로 씁니다.
    """

    def __init__(self, cfg, cam, model_path=None):
        from pop import AI
        self.cfg = cfg
        self.tf = AI.Track_Follow(cam)
        path = model_path or cfg.TRACK_MODEL
        if not os.path.exists(path):
            raise IOError('%s 가 없습니다' % path)
        self.tf.load_model(path)
        if self.tf.model is None:
            raise RuntimeError('모델을 불러오지 못했습니다: %s' % path)

    def process(self, frame):
        ret = self.tf.run(frame)
        if ret is None:
            return LaneResult(confidence=0.0)
        return LaneResult(offset=float(np.clip(ret['x'], -1, 1)), confidence=1.0)

    def draw(self, frame, result):
        out = frame.copy()
        tx = int((result.offset + 1) / 2.0 * out.shape[1])
        cv2.circle(out, (tx, 150), 6, (255, 0, 0), 2)     # 매뉴얼 예제와 같은 표시
        return out
