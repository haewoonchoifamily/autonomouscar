# -*- coding: utf-8 -*-
"""
자율주행 전 점검/보정 도구 (AutoCar 에서 실행).

  python3 calibrate.py            센서값 확인 + 카메라 ROI/차선 마스크 이미지 저장 (차량 정지 상태)
  python3 calibrate.py --drive    추가로 조향-yaw 방향(YAW_STEER_SIGN)과 직진 보정(STEER_TRIM) 측정
                                  ※ 앞뒤로 1m 이상 빈 공간에서 실행하세요.

결과로 나온 값을 config.py 에 적어 넣으면 됩니다.
"""
import argparse
import os
import sys
import time

import cv2

from config import Config
from controller import wrap_deg
from hardware import RealCar
from lane import LaneDetector
from obstacle import analyze_scan


def check_sensors(hw, cfg):
    print('--- 센서 확인 ---')
    print('초음파 (전방, 후방) cm :', hw.ultrasonic())
    print('yaw (deg)            :', hw.yaw())
    print('CdS 조도              :', hw.light())
    print('배터리 전압 (V)       :', hw.battery())
    vectors = hw.lidar_scan()
    if vectors:
        s = analyze_scan(vectors, cfg)
        print('LiDAR 통로 전방 %s cm, 좌 %s cm, 우 %s cm, 장애물 횡위치 %s cm'
              % (s.front, s.left, s.right, s.obstacle_y))
        print('  -> 차 오른쪽에 손을 대 보고 "우" 값이 줄어드는지 확인하세요.'
              ' 반대라면 config.LIDAR_CLOCKWISE = False')
    else:
        print('LiDAR                : 없음')


def check_camera(hw, cfg):
    print('--- 카메라 / 차선 검출 확인 ---')
    frame = None
    for _ in range(30):
        frame = hw.frame()
        if frame is not None:
            break
        time.sleep(0.1)
    if frame is None:
        print('카메라 영상을 받지 못했습니다.')
        return
    det = LaneDetector(cfg)
    res = det.process(frame)
    mask = res.debug[0]
    cv2.imwrite('calib_frame.jpg', frame)
    cv2.imwrite('calib_mask.jpg', mask)
    cv2.imwrite('calib_lane.jpg', det.draw(frame, res))
    print('offset %+.2f, confidence %.2f' % (res.offset, res.confidence))
    print('calib_frame.jpg / calib_mask.jpg / calib_lane.jpg 저장.')
    print('  -> calib_mask.jpg 에 차선만 하얗게 보여야 합니다. 아니면 LINE_COLOR,'
          ' WHITE_V_MIN, WHITE_S_MAX, BLACK_V_MAX, ROI_TOP/BOTTOM 을 조정하세요.')


def _yaw_change(hw, speed, steer, seconds):
    y0 = hw.yaw()
    hw.drive(speed, steer)
    time.sleep(seconds)
    hw.drive(0, steer)
    time.sleep(0.3)
    y1 = hw.yaw()
    hw.drive(-speed, steer)          # 같은 조향으로 후진해 원위치 근처로 복귀
    time.sleep(seconds)
    hw.drive(0, 0)
    time.sleep(0.5)
    if y0 is None or y1 is None:
        return None
    return wrap_deg(y1 - y0)


def check_drive(hw, cfg):
    print('--- 조향 방향 / 직진 보정 측정 (차가 움직입니다) ---')
    time.sleep(1.0)
    speed, sec = 30, 1.0
    right = _yaw_change(hw, speed, 0.6, sec)
    left = _yaw_change(hw, speed, -0.6, sec)
    straight = _yaw_change(hw, speed, cfg.STEER_TRIM, sec)
    print('우조향 yaw 변화 %s, 좌조향 %s, 직진 %s (deg)' % (right, left, straight))
    if right is None or left is None or straight is None:
        print('yaw 값을 읽지 못했습니다. 9축 센서를 확인하세요 (매뉴얼 5장 setCalibration).')
        return
    if abs(right - left) < 2.0:
        print('조향해도 yaw 가 거의 변하지 않았습니다. 바퀴가 바닥에 닿아 있는지 확인하세요.')
        return
    sign = 1 if right > left else -1
    print('YAW_STEER_SIGN = %d' % sign)
    per_unit = (right - left) / 1.2           # 조향 1 당 yaw 변화량 (deg, 같은 시간 기준)
    if abs(per_unit) > 1e-3:
        trim = cfg.STEER_TRIM - straight / per_unit
        print('STEER_TRIM = %.3f  (직진 시 %.1f° 틀어짐 보정)' % (max(-0.3, min(0.3, trim)), straight))


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--drive', action='store_true', help='차량을 움직여 조향/yaw 측정')
    args = p.parse_args()
    cfg = Config()
    hw = RealCar(cfg)
    try:
        time.sleep(1.0)
        check_sensors(hw, cfg)
        check_camera(hw, cfg)
        if args.drive:
            check_drive(hw, cfg)
    finally:
        hw.close()


if __name__ == '__main__':
    main()
    sys.stdout.flush()
    os._exit(0)     # pop 의 카메라/CAN 스레드가 남아 프로세스가 끝나지 않으므로 강제 종료
