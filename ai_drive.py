# -*- coding: utf-8 -*-
"""
AI 주행: 학습한 트랙 모델(매뉴얼 10장 Track_Model.h5)이 카메라 영상에서 조향을 예측합니다.

- 모델은 **별도 프로세스**에서 불러오고 실행합니다. TensorFlow 를 불러오는 동안(수십 초) 같은 프로세스면
  파이썬이 통째로 멈춰 제어 루프·웹 서버까지 서 버립니다 (차에서 확인함). 프로세스를 나누면
  teleop 는 그동안에도 정상 동작하고, 모델이 죽어도 teleop 는 살아 있습니다.
- 'AI 주행' 을 처음 고를 때 프로세스를 시작합니다. 프레임은 파이프로 보내고 조향 예측만 받습니다.
- 제어 루프(약 25 ms)는 가장 최근 예측만 읽고, 예측이 AI_MAX_AGE 초보다 오래되면 쓰지 않습니다 (차가 멈춤).
"""
import multiprocessing
import os
import threading
import time

import numpy as np


# ---------------------------------------------------------------------- 모델 프로세스 (자식)
def _build(kind, path):
    if kind == 'sim':
        return SimTrackModel()
    from pop import AI, Camera

    class _Cam(object):                 # Track_Follow 는 Camera 객체를 요구 (프레임은 직접 넘김)
        code = Camera.code
        width = 300
        height = 300
    tf = AI.Track_Follow(_Cam())
    tf.load_model(path)
    if tf.model is None:
        raise RuntimeError('모델을 불러오지 못했습니다: %s' % path)

    class _Model(object):
        def process(self, frame):
            ret = tf.run(frame)
            return None if ret is None else float(ret['x'])   # 이미 -1(왼쪽)~1(오른쪽)
    return _Model()


def _worker(conn, kind, path):
    try:
        model = _build(kind, path)
    except Exception as e:
        conn.send(('error', '%s: %s' % (type(e).__name__, e)))
        return
    conn.send(('ready', None))
    while True:
        try:
            frame = conn.recv()
        except EOFError:                # teleop 가 끝남
            return
        if frame is None:
            return
        try:
            conn.send(('pred', model.process(frame)))
        except Exception as e:
            conn.send(('pred_error', str(e)[:160]))


class SimTrackModel(object):
    """시뮬레이션용 가짜 모델: OpenCV 로 가운데 선을 찾고, 신경망처럼 느리게(약 60 ms) 답합니다."""

    def __init__(self, load_sec=1.5):
        from assist import LineFollower
        from config import Config
        time.sleep(load_sec)            # 모델 로딩 흉내
        self.line = LineFollower(Config())

    def process(self, frame):
        time.sleep(0.06)
        r = self.line.process(frame)
        return r.offset if r.confidence > 0 else None


# ---------------------------------------------------------------------- teleop 쪽
class AiSteer(object):
    # state: missing(모델 파일 없음) | idle(아직 안 불러옴) | loading | ready | error
    def __init__(self, cfg, spec, name):
        """spec: ('track', 모델 경로) | ('sim', None) | None(모델 없음)"""
        self.cfg = cfg
        self._spec = spec
        self.name = name
        self._state = 'idle' if spec is not None else 'missing'
        self._detail = '' if spec is not None else '%s 없음' % name
        self._lock = threading.Lock()
        self._event = threading.Event()
        self._frame = None
        self._offset = None
        self._t_pred = 0.0
        self._fps = None
        self._infer_ms = None
        self._proc = None

    def request(self):
        """AI 주행을 골랐을 때: 아직 안 불러왔으면 불러오기 시작 (실패했으면 다시 시도)."""
        with self._lock:
            if self._state not in ('idle', 'error'):
                return
            self._state, self._detail = 'loading', ''
        t = threading.Thread(target=self._run)
        t.daemon = True
        t.start()

    def submit(self, frame):
        """최신 프레임을 넘김 (모델이 바쁘면 이전 프레임은 버려짐)."""
        if self._state != 'ready':
            return
        with self._lock:
            self._frame = frame
        self._event.set()

    def offset(self, now):
        """최근 예측 조향 (-1~1). 너무 오래됐거나 없으면 None."""
        with self._lock:
            if self._offset is None or now - self._t_pred > self.cfg.AI_MAX_AGE:
                return None
            return self._offset

    def state(self):
        return self._state

    def status(self):
        with self._lock:
            return {'state': self._state, 'detail': self._detail, 'model': self.name,
                    'fps': None if self._fps is None else round(self._fps, 1),
                    'infer_ms': None if self._infer_ms is None else int(round(self._infer_ms)),
                    'offset': None if self._offset is None else round(self._offset, 2)}

    def _fail(self, msg):
        print('[ai] %s' % msg)
        with self._lock:
            self._state, self._detail = 'error', msg[:160]
            self._offset = None
        if self._proc is not None and self._proc.is_alive():
            self._proc.terminate()
        self._proc = None

    def _run(self):
        t0 = time.time()
        ctx = multiprocessing.get_context('spawn')      # 카메라 스레드가 있는 프로세스를 fork 하지 않음
        conn, child = ctx.Pipe()
        kind, path = self._spec
        proc = ctx.Process(target=_worker, args=(child, kind, path))
        proc.daemon = True
        proc.start()
        self._proc = proc
        if not conn.poll(self.cfg.AI_LOAD_TIMEOUT):
            return self._fail('모델 로드 시간 초과 (%d초)' % self.cfg.AI_LOAD_TIMEOUT)
        try:
            kind_msg, detail = conn.recv()
        except EOFError:
            return self._fail('모델 프로세스가 종료됨')
        if kind_msg != 'ready':
            return self._fail('모델 로드 실패: %s' % detail)
        print('[ai] 모델 준비 완료 (%.1f 초, 별도 프로세스 pid %d): %s' % (time.time() - t0, proc.pid, self.name))
        with self._lock:
            self._state, self._detail = 'ready', ''
        t_prev = None
        while True:
            self._event.wait()
            self._event.clear()
            with self._lock:
                frame, self._frame = self._frame, None
            if frame is None:
                continue
            t1 = time.time()
            try:
                conn.send(frame)
                if not conn.poll(self.cfg.AI_INFER_TIMEOUT):
                    return self._fail('모델 응답 없음 (%.0f초)' % self.cfg.AI_INFER_TIMEOUT)
                kind_msg, value = conn.recv()
            except (EOFError, OSError) as e:
                return self._fail('모델 프로세스 연결 끊김: %s' % e)
            t2 = time.time()
            with self._lock:
                self._infer_ms = (t2 - t1) * 1000.0
                if kind_msg == 'pred' and value is not None:
                    self._offset = float(np.clip(value, -1.0, 1.0))
                    self._t_pred = t2
                if t_prev is not None:
                    fps = 1.0 / max(1e-3, t2 - t_prev)
                    self._fps = fps if self._fps is None else 0.8 * self._fps + 0.2 * fps
            t_prev = t2


def track_model_spec(cfg, base_dir):
    """실제 차: 직접 학습한 Track_Model.h5 가 있으면 (이름, ('track', 경로)), 없으면 (이름, None).
    pop 에 들어 있는 기본 Track_Follow.h5 는 이 차의 Python 3.6 에서 열리지 않아(bad marshal data) 쓰지 않습니다."""
    path = cfg.TRACK_MODEL if os.path.isabs(cfg.TRACK_MODEL) else os.path.join(base_dir, cfg.TRACK_MODEL)
    name = os.path.basename(path)
    return name, (('track', path) if os.path.exists(path) else None)
