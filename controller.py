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
