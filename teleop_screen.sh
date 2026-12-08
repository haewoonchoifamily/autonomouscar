#!/bin/bash
# AutoCar 화면에 메인 메뉴(상태·접속 주소)를 띄웁니다 (부팅 후 바탕화면 자동 실행).
# 이 이미지의 Chromium 은 실행 즉시 종료되므로 OpenCV 창(teleop_screen.py)을 씁니다.
cd "$(dirname "$0")" || exit 1
export LANG=C.UTF-8 PYTHONIOENCODING=utf-8
exec python3 teleop_screen.py > /tmp/teleop_screen.log 2>&1
