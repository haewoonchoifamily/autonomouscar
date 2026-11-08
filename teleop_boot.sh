#!/bin/bash
# AutoCar 가 켜지면 원격 조종(teleop.py)을 자동으로 실행합니다.
# 같은 핫스팟에 연결된 휴대폰·PC 브라우저에서 http://<AutoCar 핫스팟 주소>:8080 으로 조종합니다.
#
# 등록:      (crontab -l 2>/dev/null; echo "@reboot $HOME/autocar_autonomous/teleop_boot.sh") | crontab -
# 해제:      crontab -l | grep -v teleop_boot | crontab -
# 다시 시작: ./teleop_boot.sh --now      (PC 의 deploy.ps1 이 코드를 올린 뒤 호출)
# 지금 끄기: pkill -f "python3 -u teleop.py"   (autodrive.py·Jupyter 로 카메라를 쓰기 전에)
cd "$(dirname "$0")" || exit 1
export LANG=C.UTF-8 PYTHONIOENCODING=utf-8       # 부팅 환경엔 한글 로케일이 없어 print 가 실패함

if [ "$1" = "--now" ]; then
    pkill -f "python3 -u teleop.py" && sleep 2
else
    sleep 20                                     # 카메라(nvargus)·CAN·Wi-Fi 가 준비될 때까지 대기
    pgrep -f "python3 -u teleop.py" > /dev/null && exit 0
fi
exec python3 -u teleop.py --max-speed 99 > teleop.log 2>&1 < /dev/null
