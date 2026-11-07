# -*- coding: utf-8 -*-
"""
AIoT AutoCar III 자율주행 메인 프로그램.

카메라(차선) + 초음파(전/후방) + LiDAR(옵션) + 9축 센서(yaw) + CdS + 배터리 +
YOLO 객체 탐지(옵션)를 종합해 주행합니다.

우선순위 (위가 가장 높음)
  1. 배터리 부족              -> 정지
  2. 회피 동작 진행 중         -> 후진 / 빈 쪽으로 선회
  3. 전방 장애물 STOP_DIST 이내 -> 정지, BLOCK_WAIT_SEC 후 LiDAR 로 빈 쪽을 찾아 회피
     (후진으로 공간 확보 -> PASS_SEC 동안 차선 안에서 빈 쪽으로 치우쳐 통과)
  4. 사람/신호등/정지 표지판   -> 정지 (YOLO 모델이 있을 때)
  5. 차선 주행 (PID)           -> 곡선·장애물 거리·표지판 상한에 따라 속도 조절
     차선을 잃으면 yaw 로 방향 유지하며 저속, LOST_TIMEOUT_SEC 후 정지

실행 예
  AutoCar 에서     : python3 autodrive.py --show
  바퀴 띄우고 시험 : python3 autodrive.py --dry-run
  PC 시뮬레이션    : python autodrive.py --sim --duration 30 --obstacle 6
"""
import argparse
import os
import sys
import time

import cv2

from config import Config
from controller import HeadingHold, SteeringPID, clip, plan_speed
from lane import LaneDetector, TrackModelFollower
from obstacle import DistanceFusion, LidarMonitor
from signs import ObjectDetector, SignPolicy


def _fmt(v):
    return '  -  ' if v is None else '%5.0f' % v


class AutoDriver(object):
    def __init__(self, hw, cfg, follower, detector=None, dry_run=False):
        self.hw = hw
        self.cfg = cfg
        self.follower = follower
        self.detector = detector
        self.dry_run = dry_run
        self.pid = SteeringPID(cfg)
        self.heading = HeadingHold(cfg)
        self.fusion = DistanceFusion(cfg)
        self.policy = SignPolicy(cfg)
        self.lidar = None
        if cfg.USE_LIDAR and hw.has_lidar():
            self.lidar = LidarMonitor(hw, cfg)
            self.lidar.start()

        self.state = 'CRUISE'
        self.state_until = 0.0
        self.block_since = None
        self.lost_since = None
        self.avoid_side = 0
        self.pass_started = 0.0
        self.detections = []
        self.frame_no = 0
        self.low_battery = False
        self.next_aux = 0.0
        self.t_prev = None
        self.t_print = 0.0
        self.last = {}

    # ---------------------------------------------------------------- 보조 센서
    def _aux_sensors(self, now):
        if now < self.next_aux:
            return
        self.next_aux = now + self.cfg.AUX_SENSOR_PERIOD
        volt = self.hw.battery()
        if volt is not None and 1.0 < volt < self.cfg.BATTERY_LOW_V:
            if not self.low_battery:
                print('[warn] 배터리 전압 낮음 (%.1fV) -> 정지합니다. 충전하세요.' % volt)
                self.hw.beep()
            self.low_battery = True
        light = self.hw.light()
        if light is not None:
            dark = (light < self.cfg.DARK_LIGHT_LEVEL) == self.cfg.DARK_WHEN_BELOW
            self.hw.lamp(1 if dark else 0, 1 if (dark or self.state != 'CRUISE') else 0)

    def _free_side(self, lid):
        """
        비켜 갈 방향: -1(왼쪽) / 1(오른쪽) / None(양쪽 다 막힘).
        장애물이 통로 오른쪽에 치우쳐 있으면 왼쪽으로(반대도 같음) 가되,
        그쪽 옆 섹터가 막혀 있으면 반대쪽을 고릅니다.
        """
        if lid is None:
            return None
        far = 10000.0
        room = {-1: far if lid.left is None else lid.left,
                1: far if lid.right is None else lid.right}
        if lid.obstacle_y is not None:
            preferred = -1 if lid.obstacle_y > 0 else 1
        else:
            preferred = -1 if room[-1] > room[1] else 1
        for side in (preferred, -preferred):
            if room[side] >= 2 * self.cfg.STOP_DIST:
                return side
        return None

    # ---------------------------------------------------------------- 판단
    def decide(self, now, dt, lane, front, rear, lid, yaw):
        """returns (speed, steer, 상태 문자열)"""
        c = self.cfg
        if self.low_battery:
            return 0, 0.0, 'LOW_BATTERY'

        # ---- 회피 동작: 후진으로 공간 확보 -> PASS (차선 안에서 빈 쪽으로 치우쳐 통과)
        if self.state == 'REVERSE':
            rear_ok = rear is None or rear >= c.REAR_MIN_DIST
            room = front is not None and front < c.SLOW_DIST
            if now < self.state_until and rear_ok and room:
                # 후진하면서 반대로 살짝 조향 -> 차 앞머리가 빈 쪽을 향함
                return -c.AVOID_SPEED, -self.avoid_side * 0.5, 'REVERSE'
            self.state, self.state_until = 'PASS', now + c.PASS_SEC
            self.pass_started = now
            self.pid.reset()
        if self.state == 'PASS':
            # 장애물이 정면에도, 지나온 쪽 옆에도 없으면 일찍 차선 중앙 주행으로 복귀
            if lid is not None and now - self.pass_started > 0.8:
                beside = lid.right if self.avoid_side < 0 else lid.left
                front_clear = front is None or front > c.SLOW_DIST
                if front_clear and (beside is None or beside > c.SLOW_DIST):
                    self.state = 'CRUISE'
            if now > self.state_until:
                self.state = 'CRUISE'

        # ---- 전방 장애물 정지
        stop_dist = c.STOP_DIST + (c.CLEAR_HYST if self.state == 'BLOCKED' else 0)
        if front is not None and front < stop_dist:
            if self.state != 'BLOCKED':
                self.state, self.block_since = 'BLOCKED', now
                self.hw.beep()
            if c.AVOID_ENABLE and lid is not None and now - self.block_since > c.BLOCK_WAIT_SEC:
                side = self._free_side(lid)
                rear_ok = rear is None or rear >= c.REAR_MIN_DIST
                if side is not None and rear_ok:
                    self.avoid_side = side
                    self.state, self.state_until = 'REVERSE', now + c.REVERSE_SEC
                    return -c.AVOID_SPEED, -side * 0.5, 'REVERSE'
            return 0, self.pid.prev_out, 'BLOCKED'
        if self.state == 'BLOCKED':
            self.state = 'CRUISE'

        # ---- 교통 표지판 / 신호등 / 보행자
        must_stop, cap, reason = self.policy.update(self.detections, now)
        if must_stop:
            return 0, self.pid.prev_out, 'STOP:' + reason

        # ---- 차선 주행
        if lane.confidence >= c.MIN_CONFIDENCE:
            self.lost_since = None
            self.heading.remember(yaw)
            offset = lane.offset
            if self.state == 'PASS':
                offset = clip(offset + self.avoid_side * c.PASS_BIAS, -1.0, 1.0)
            steer = self.pid.update(offset, lane.heading, dt)
            status = self.state
        else:
            if self.lost_since is None:
                self.lost_since = now
            if now - self.lost_since > c.LOST_TIMEOUT_SEC:
                self.pid.reset()
                return 0, 0.0, 'LOST'
            hold = self.heading.steer(yaw)
            steer = self.pid.limit(hold if hold is not None else self.pid.prev_out)
            cap = c.LOST_SPEED if cap is None else min(cap, c.LOST_SPEED)
            status = 'SEARCH' if self.state == 'CRUISE' else self.state + '/SEARCH'

        # ---- 감속 구간에서 LiDAR 로 빈 쪽으로 살짝 비켜 감
        if lid is not None and front is not None and front < c.SLOW_DIST and c.NUDGE_GAIN > 0:
            side = self.avoid_side if self.state == 'PASS' else self._free_side(lid)
            if side is not None:
                closeness = 1.0 - (front - c.STOP_DIST) / float(c.SLOW_DIST - c.STOP_DIST)
                steer = self.pid.limit(steer + c.NUDGE_GAIN * side * clip(closeness, 0, 1))
                status += '+NUDGE'

        return plan_speed(c, steer, front, cap), steer, status

    # ---------------------------------------------------------------- 1 주기
    def step(self):
        now = time.time()
        dt = 0.0 if self.t_prev is None else now - self.t_prev
        self.t_prev = now

        frame = self.hw.frame()
        if frame is None:
            self.hw.stop()
            return None
        lane = self.follower.process(frame)
        front_us, rear_us = self.hw.ultrasonic()
        lid = self.lidar.snapshot() if self.lidar is not None else None
        front = self.fusion.update(lid.front if lid is not None else None, front_us)
        yaw = self.hw.yaw()
        self._aux_sensors(now)

        if self.detector is not None and self.frame_no % self.cfg.YOLO_EVERY == 0:
            try:
                self.detections = self.detector.detect(frame)
            except Exception as e:
                print('[yolo] 탐지 오류: %s' % e)
                self.detections = []
        self.frame_no += 1

        speed, steer, status = self.decide(now, dt, lane, front, rear_us, lid, yaw)
        self.hw.drive(0 if self.dry_run else speed, steer)

        self.last = dict(status=status, speed=speed, steer=steer, lane=lane, front=front,
                         front_us=front_us, rear_us=rear_us, lid=lid, yaw=yaw)
        if now - self.t_print > 0.5:
            self.t_print = now
            print('%-14s spd %4.0f steer %+5.2f | lane off %+5.2f conf %.1f | front %s (us %s, rear %s)'
                  ' lidar L/F/R %s/%s/%s | %s'
                  % (status, speed, steer, lane.offset, lane.confidence, _fmt(front), _fmt(front_us),
                     _fmt(rear_us), _fmt(lid.left if lid else None), _fmt(lid.front if lid else None),
                     _fmt(lid.right if lid else None),
                     ','.join(d.name for d in self.detections) or '-'))
        return frame

    def overlay(self, frame):
        out = self.follower.draw(frame, self.last['lane'])
        info = '%s spd %.0f st %+.2f' % (self.last['status'], self.last['speed'], self.last['steer'])
        cv2.putText(out, info, (5, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1, cv2.LINE_AA)
        front = self.last['front']
        cv2.putText(out, 'front %s cm' % ('-' if front is None else '%.0f' % front), (5, 32),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1, cv2.LINE_AA)
        for d in self.detections:
            x1, y1, x2, y2 = [int((v + 1) / 2.0 * s) for v, s in zip(d.box, (out.shape[1], out.shape[0]) * 2)]
            cv2.rectangle(out, (x1, y1), (x2, y2), (0, 255, 255), 1)
            cv2.putText(out, d.name, (x1, max(10, y1 - 3)), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 255), 1)
        return out

    def close(self):
        if self.lidar is not None:
            self.lidar.stop()
        self.hw.close()


def build(args, cfg):
    if args.sim:
        from hardware import SimCar
        hw = SimCar(cfg, obstacle_at=args.obstacle)
    else:
        from hardware import RealCar
        hw = RealCar(cfg)

    follower = None
    if not args.sim and not args.no_model and os.path.exists(cfg.TRACK_MODEL):
        try:
            follower = TrackModelFollower(cfg, hw.cam)
            print('[init] 학습된 트랙 모델 사용: %s' % cfg.TRACK_MODEL)
        except Exception as e:
            print('[init] 트랙 모델 로드 실패 -> OpenCV 차선 검출 사용: %s' % e)
    if follower is None:
        follower = LaneDetector(cfg)
        print('[init] OpenCV 차선 검출 사용 (색=%s, 모드=%s)' % (cfg.LINE_COLOR, cfg.LANE_MODE))

    detector = None
    if not args.sim and not args.no_yolo and os.path.exists(cfg.YOLO_MODEL):
        try:
            detector = ObjectDetector(cfg, hw.cam)
            print('[init] YOLO 객체 탐지 사용: %s' % cfg.YOLO_MODEL)
        except Exception as e:
            print('[init] YOLO 로드 실패 -> 표지판 인식 없이 주행: %s' % e)
    return hw, follower, detector


def main():
    p = argparse.ArgumentParser(description='AutoCar III 자율주행')
    p.add_argument('--sim', action='store_true', help='PC 시뮬레이션 (pop 라이브러리 불필요)')
    p.add_argument('--obstacle', type=float, default=None, help='[sim] 장애물 위치 (주행거리 m)')
    p.add_argument('--duration', type=float, default=0, help='N 초 후 자동 종료 (0=무한)')
    p.add_argument('--dry-run', action='store_true', help='모터는 돌리지 않고 조향만 (바퀴 띄우고 시험)')
    p.add_argument('--show', action='store_true', help='디버그 영상 창 표시 (ESC 로 종료)')
    p.add_argument('--record', default=None, help='디버그 영상을 파일로 저장 (예: run.avi)')
    p.add_argument('--no-lidar', action='store_true')
    p.add_argument('--no-yolo', action='store_true')
    p.add_argument('--no-model', action='store_true', help='Track_Model.h5 가 있어도 OpenCV 사용')
    p.add_argument('--line-color', choices=['white', 'black', 'edge'], default=None)
    p.add_argument('--lane-mode', choices=['two_lines', 'center_line'], default=None)
    p.add_argument('--speed', type=int, default=None, help='순항 속도 0~99')
    args = p.parse_args()

    cfg = Config()
    if args.no_lidar:
        cfg.USE_LIDAR = False
    if args.line_color:
        cfg.LINE_COLOR = args.line_color
    if args.lane_mode:
        cfg.LANE_MODE = args.lane_mode
    if args.speed is not None:
        cfg.CRUISE_SPEED = args.speed

    hw, follower, detector = build(args, cfg)
    driver = AutoDriver(hw, cfg, follower, detector, dry_run=args.dry_run)
    writer = None
    period = 1.0 / cfg.LOOP_HZ
    t_start = time.time()
    print('[run] 자율주행 시작 (Ctrl+C 로 정지)')
    try:
        while True:
            t0 = time.time()
            frame = driver.step()
            if frame is not None and (args.show or args.record):
                view = driver.overlay(frame)
                if args.record:
                    if writer is None:
                        writer = cv2.VideoWriter(args.record, cv2.VideoWriter_fourcc(*'XVID'),
                                                 cfg.LOOP_HZ, (view.shape[1], view.shape[0]))
                    writer.write(view)
                if args.show:
                    cv2.imshow('autodrive', view)
                    if cv2.waitKey(1) == 27:
                        break
            if args.duration and time.time() - t_start > args.duration:
                break
            time.sleep(max(0.0, period - (time.time() - t0)))
    except KeyboardInterrupt:
        pass
    finally:
        driver.close()
        if writer is not None:
            writer.release()
        if args.show:
            cv2.destroyAllWindows()
        print('[run] 정지했습니다.')
        if args.sim:
            print('[sim] ' + hw.report())


if __name__ == '__main__':
    main()
    sys.stdout.flush()
    os._exit(0)     # pop 의 카메라/CAN 스레드가 남아 프로세스가 끝나지 않으므로 강제 종료
