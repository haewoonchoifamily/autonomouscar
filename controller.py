# -*- coding: utf-8 -*-
"""조향 PID, 속도 결정, 9축 센서 방향 유지 (매뉴얼 6장 차량 자세 제어를 응용)."""


def clip(v, lo, hi):
    return max(lo, min(hi, v))


def wrap_deg(a):
    """각도 차이를 -180 ~ 180 으로"""
    return (a + 180.0) % 360.0 - 180.0


class SteeringPID(object):
    def __init__(self, cfg):
        self.cfg = cfg
        self.integral = 0.0
        self.prev_err = None
        self.prev_out = 0.0

    def reset(self):
        self.integral = 0.0
        self.prev_err = None

    def update(self, offset, heading, dt):
        c = self.cfg
        err = offset
        deriv = 0.0 if self.prev_err is None or dt <= 0 else (err - self.prev_err) / dt
        self.prev_err = err
        self.integral = clip(self.integral + err * dt, -1.0, 1.0)
        out = c.KP * err + c.KI * self.integral + c.KD * deriv + c.K_HEADING * heading
        return self.limit(out + c.STEER_TRIM)

    def limit(self, target):
        """조향 변화율 제한 (서보 급조향·흔들림 방지)"""
        r = self.cfg.STEER_RATE
        out = clip(target, self.prev_out - r, self.prev_out + r)
        out = clip(out, -1.0, 1.0)
        self.prev_out = out
        return out


class PID(object):
    """
    보조 주행 조향 PID. 오차 e(-1~1, + 면 목표가 오른쪽) -> 조향(-out_limit~out_limit).
    - 적분: ±i_limit 로 제한, 출력이 한계에 걸린 채 같은 방향으로 더 쌓이면 적분하지 않음 (와인드업 방지)
    - 미분: 오차가 새 값으로 바뀔 때만 계산 (카메라 20fps·LiDAR 10Hz 라 제어 주기마다 같은 값이 반복됨),
            잡음을 줄이려고 저역통과 (d_alpha)
    """

    def __init__(self, kp, ki, kd, out_limit=1.0, i_limit=0.5, d_alpha=0.4):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.out_limit = out_limit
        self.i_limit = i_limit
        self.d_alpha = d_alpha
        self.reset()

    def set_gains(self, kp, ki, kd):
        self.kp, self.ki, self.kd = kp, ki, kd

    def gains(self):
        return [self.kp, self.ki, self.kd]

    def reset(self):
        self.integral = 0.0
        self.deriv = 0.0
        self.prev_err = None
        self.t_err = None       # 오차가 마지막으로 바뀐 시각
        self.t_prev = None      # 마지막 update 시각
        self.terms = (0.0, 0.0, 0.0)

    def update(self, err, now):
        dt = 0.0 if self.t_prev is None else max(0.0, min(0.5, now - self.t_prev))
        self.t_prev = now
        if self.prev_err is None:
            self.prev_err, self.t_err = err, now
        elif err != self.prev_err:
            span = max(1e-3, now - self.t_err)
            raw = (err - self.prev_err) / span
            self.deriv = self.d_alpha * raw + (1 - self.d_alpha) * self.deriv
            self.prev_err, self.t_err = err, now
        elif now - self.t_err > 0.3:        # 오래 안 바뀌면 미분은 0 으로
            self.deriv *= 0.5
        old_i = self.integral
        self.integral = clip(self.integral + err * dt, -self.i_limit, self.i_limit)
        p, i, d = self.kp * err, self.ki * self.integral, self.kd * self.deriv
        raw_out = p + i + d
        if abs(raw_out) > self.out_limit and raw_out * err > 0:   # 포화 중에는 적분을 더하지 않음
            self.integral = old_i
            i = self.ki * self.integral
            raw_out = p + i + d
        self.terms = (p, i, d)
        return clip(raw_out, -self.out_limit, self.out_limit)


class HeadingHold(object):
    """차선을 잃었을 때, 마지막으로 차선을 잘 따라가던 순간의 yaw 를 유지"""

    def __init__(self, cfg):
        self.cfg = cfg
        self.target = None

    def remember(self, yaw):
        if yaw is not None:
            self.target = yaw

    def steer(self, yaw):
        if not self.cfg.USE_HEADING_HOLD or yaw is None or self.target is None:
            return None
        err = wrap_deg(self.target - yaw)      # + 이면 목표가 yaw 증가 방향
        return clip(self.cfg.YAW_STEER_SIGN * self.cfg.K_YAW * err, -0.6, 0.6)


def plan_speed(cfg, steer, front_cm, cap=None):
    """곡선에서 감속, 장애물이 가까워질수록 감속, 표지판 속도 상한 적용"""
    speed = cfg.CRUISE_SPEED * (1.0 - cfg.CURVE_SLOWDOWN * abs(steer))
    if front_cm is not None and front_cm < cfg.SLOW_DIST:
        ratio = (front_cm - cfg.STOP_DIST) / float(cfg.SLOW_DIST - cfg.STOP_DIST)
        speed *= clip(ratio, 0.0, 1.0)
    if cap is not None:
        speed = min(speed, cap)
    return max(speed, cfg.MIN_SPEED)
