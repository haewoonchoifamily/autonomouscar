# -*- coding: utf-8 -*-
"""
AutoCar 화면용 메인 메뉴 (부팅 후 바탕화면에 자동으로 뜸).

Jetson 의 Chromium 이 이 이미지에서 실행되지 않아, OpenCV 창으로 상태와 접속 주소를 보여 줍니다.
같은 핫스팟의 휴대폰·PC 에서 화면에 나온 주소로 접속해 조종합니다.
/status 만 읽으므로 조종권을 가져가지 않습니다. Q 또는 ESC 로 닫습니다.
(OpenCV 글꼴은 한글을 그리지 못해 화면 글자는 영어입니다.)
"""
import json
import subprocess
import time
import urllib.request

import cv2
import numpy as np

URL = 'http://127.0.0.1:8080'
W, H = 800, 480
WIN = 'AutoCar'


def addresses():
    try:
        out = subprocess.check_output(['ip', '-4', '-o', 'addr', 'show', 'up'], timeout=3).decode()
    except (OSError, subprocess.SubprocessError):
        return {}
    found = {}
    for line in out.splitlines():
        p = line.split()
        if len(p) > 3 and p[1] in ('wlan0', 'eth0'):
            found[p[1]] = p[3].split('/')[0]
    return found


def text(img, s, x, y, scale=0.7, color=(235, 235, 235), thick=1):
    cv2.putText(img, s, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, thick, cv2.LINE_AA)


def render(st, addr, err):
    img = np.full((H, W, 3), (26, 22, 20), np.uint8)
    text(img, 'AutoCar  Main Menu', 30, 55, 1.1, (255, 255, 255), 2)
    if err:
        text(img, 'Waiting for teleop.py ...', 30, 110, 0.8, (80, 170, 240), 2)
    else:
        gear = st.get('gear', 'P')
        color = (80, 200, 60) if gear == 'D' else (50, 165, 240)
        cv2.rectangle(img, (W - 190, 20), (W - 30, 120), color, -1)
        text(img, gear, W - 135, 98, 2.6, (20, 20, 20), 6)
        text(img, 'DRIVE' if gear == 'D' else 'PARK', W - 175, 145, 0.7, color, 2)
        bat = st.get('battery')
        cam = st.get('camera') or {}
        text(img, 'Mode: %s   Speed: %s' % (st.get('mode', '-'), st.get('speed', 0)), 30, 105)
        text(img, 'Battery: %s V   Camera: %s fps   Loop: %s ms' % (
            '-' if bat is None else '%.1f' % bat, cam.get('fps', '-'), st.get('loop_ms', '-')), 30, 140)
        if st.get('blocked'):
            text(img, 'STOP: obstacle / battery', 30, 175, 0.7, (80, 80, 240), 2)
    y = 230
    text(img, 'Open on a phone or PC on the same hotspot:', 30, y, 0.75, (180, 200, 210))
    wl = addr.get('wlan0')
    if wl:
        text(img, 'http://%s:8080' % wl, 30, y + 50, 1.15, (255, 255, 255), 2)
        text(img, 'https://%s:8443   (phone tilt control)' % wl, 30, y + 95, 0.8, (200, 220, 255), 2)
    else:
        text(img, 'Hotspot not connected yet - retrying...', 30, y + 50, 0.9, (80, 170, 240), 2)
    if addr.get('eth0'):
        text(img, 'Cable (upload): %s' % addr['eth0'], 30, y + 145, 0.65, (160, 160, 160))
    text(img, time.strftime('%H:%M:%S') + '    Q / ESC: close', 30, H - 20, 0.55, (130, 130, 130))
    return img


def main():
    cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
    cv2.setWindowProperty(WIN, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)
    addr, t_addr = {}, 0.0
    while True:
        now = time.time()
        if now - t_addr > 5:
            addr, t_addr = addresses(), now
        try:
            st = json.load(urllib.request.urlopen(URL + '/status', timeout=2))
            err = None
        except Exception as e:     # 서버가 아직 안 떴거나 재시작 중
            st, err = {}, e
        cv2.imshow(WIN, render(st, addr, err))
        if cv2.waitKey(1000) & 0xFF in (ord('q'), 27):
            break
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
