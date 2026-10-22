# -*- coding: utf-8 -*-
"""
YOLO 객체 탐지 결과에 따른 교통 규칙 (매뉴얼 11장).

ObjectDetector : AI.Object_Follow 로 TensorRT 변환한 yolov4-tiny-custom 모델 실행
SignPolicy     : 탐지 결과 -> (정지 여부, 속도 상한, 이유)

박스 좌표는 매뉴얼 예제처럼 -1~1 정규화 좌표 [x1, y1, x2, y2] 로 가정합니다.
면적 기준값(0.05, 0.01, 0.1 ...)도 매뉴얼 예제의 값을 따랐습니다.
"""
import time


class Detection(object):
    __slots__ = ('name', 'box', 'area', 'cx')

    def __init__(self, name, box):
        self.name = name
        self.box = box
        self.area = abs(box[2] - box[0]) * abs(box[3] - box[1])
        self.cx = (box[0] + box[2]) / 2.0


class ObjectDetector(object):
    def __init__(self, cfg, cam):
        from pop import AI
        self.cfg = cfg
        self.of = AI.Object_Follow(cam)
        self.of.load_model(cfg.YOLO_MODEL)

    def detect(self, frame):
        dets = []
        for ex in self.of.detect(frame) or []:
            # 매뉴얼: values = list(ex.values()) -> [클래스 번호, 박스, ...]
            values = list(ex.values())
            label, box = values[0], values[1]
            if isinstance(label, int) and 0 <= label < len(self.cfg.YOLO_CLASSES):
                label = self.cfg.YOLO_CLASSES[label]
            dets.append(Detection(str(label), [float(v) for v in box[:4]]))
        return dets


class SignPolicy(object):
    def __init__(self, cfg):
        self.cfg = cfg
        self.hold_until = 0.0           # 표지판 때문에 정지해 있는 종료 시각
        self.hold_reason = ''
        self.cooldown = {}              # 표지판 이름 -> 다시 반응 가능한 시각
        self.speed_cap = None
        self.cap_until = 0.0

    def _timed_stop(self, name, seconds, now):
        if now < self.cooldown.get(name, 0.0):
            return
        self.hold_until = now + seconds
        self.hold_reason = name
        self.cooldown[name] = now + seconds + self.cfg.SIGN_COOLDOWN_SEC

    def update(self, detections, now=None):
        """returns (must_stop, speed_cap 또는 None, reason)"""
        c = self.cfg
        now = time.time() if now is None else now
        stop_reason = None
        for d in sorted(detections, key=lambda d: -d.area):
            if d.name in ('person', 'deer'):
                if d.area > 0.05 and abs(d.cx) < 0.6:    # 크게(가깝게) 정면에 있을 때
                    stop_reason = stop_reason or d.name
            elif d.name in ('lightstop', 'lightwait'):
                if d.area >= 0.01:
                    stop_reason = stop_reason or d.name
            elif d.name == 'signstop':
                if d.area > 0.1:
                    self._timed_stop(d.name, c.SIGN_STOP_SEC, now)
            elif d.name == 'signcross':
                if d.area > 0.1:
                    self._timed_stop(d.name, c.CROSS_STOP_SEC, now)
            elif d.name == 'sign30':
                if d.area >= 0.02:
                    self.speed_cap, self.cap_until = c.SPEED_LIMIT_30, now + c.SPEED_LIMIT_SEC
            elif d.name == 'sign50':
                if d.area >= 0.02:
                    self.speed_cap, self.cap_until = c.SPEED_LIMIT_50, now + c.SPEED_LIMIT_SEC
            # lightgo / lightturn / signturn: 정지 조건을 만들지 않음 (차선 주행 계속)

        if now > self.cap_until:
            self.speed_cap = None
        if stop_reason:
            return True, self.speed_cap, stop_reason
        if now < self.hold_until:
            return True, self.speed_cap, self.hold_reason
        return False, self.speed_cap, ''
