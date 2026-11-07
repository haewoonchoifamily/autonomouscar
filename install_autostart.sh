#!/bin/bash
# 부팅 자동 실행 설정 (AutoCar 에서 한 번 실행, sudo 불필요)
#   1) 부팅하면 teleop.py (원격 조종 서버) 자동 실행   -> crontab @reboot
#   2) 바탕화면이 뜨면 AutoCar 화면에 메인 메뉴 표시    -> ~/.config/autostart
# 핫스팟은 NetworkManager 가 계속 다시 연결합니다 (hotspot_join.sh 에서 autoconnect-retries 0 설정).
# 되돌리기: ./install_autostart.sh --remove
DIR="$(cd "$(dirname "$0")" && pwd)"
DESKTOP="$HOME/.config/autostart/autocar-menu.desktop"

if [ "$1" = "--remove" ]; then
    crontab -l 2>/dev/null | grep -v teleop_boot | crontab -
    rm -f "$DESKTOP"
    echo "자동 실행을 껐습니다."
    exit 0
fi

chmod +x "$DIR/teleop_boot.sh" "$DIR/teleop_screen.sh"
(crontab -l 2>/dev/null | grep -v teleop_boot; echo "@reboot $DIR/teleop_boot.sh") | crontab -
mkdir -p "$HOME/.config/autostart"
cat > "$DESKTOP" <<EOF
[Desktop Entry]
Type=Application
Name=AutoCar 메인 메뉴
Exec=$DIR/teleop_screen.sh
X-GNOME-Autostart-enabled=true
NoDisplay=false
EOF
echo "설정 완료:"
echo "  crontab   : $(crontab -l | grep teleop_boot)"
echo "  바탕화면  : $DESKTOP"
nmcli -t -f NAME,AUTOCONNECT,AUTOCONNECT-PRIORITY connection show 2>/dev/null | grep -v ':no:' | head -5 | sed 's/^/  Wi-Fi 자동연결: /'
