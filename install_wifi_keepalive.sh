#!/bin/bash
# 핫스팟 자동 재연결 서비스를 설치합니다 (한 번만, sudo 필요).
#   sudo bash install_wifi_keepalive.sh            설치·시작
#   sudo bash install_wifi_keepalive.sh --remove   제거
#
# 하는 일
#  1) wifi_keepalive.sh 를 /usr/local/bin 에 복사하고 systemd 서비스 autocar-wifi 로 등록 (부팅 때 자동 시작)
#     -> Wi-Fi 가 끊겨 있으면 15초마다 '해운의 S25 Edge' 를 찾아 연결
#  0) Wi-Fi 드라이버(iwlwifi)를 지금 불러오고, 부팅 때마다 불러오도록 등록
#  2) 핫스팟 프로필: 자동 연결 켬, 우선순위 10, 재시도 무제한, Wi-Fi 절전 끔 (절전이 연결을 자주 끊음)
set -e
[ "$(id -u)" = "0" ] || { echo "sudo 로 실행하세요: sudo bash $0"; exit 1; }

SSID="해운의 S25 Edge"
DIR="$(cd "$(dirname "$0")" && pwd)"
BIN=/usr/local/bin/autocar_wifi_keepalive.sh
UNIT=/etc/systemd/system/autocar-wifi.service

if [ "$1" = "--remove" ]; then
    systemctl disable --now autocar-wifi 2>/dev/null || true
    rm -f "$UNIT" "$BIN" /etc/modules-load.d/autocar-wifi.conf
    systemctl daemon-reload
    echo "제거했습니다."
    exit 0
fi

# 부팅 때 Wi-Fi 드라이버를 항상 불러오도록 (가끔 자동으로 안 올라와 wlan0 이 없음)
echo iwlwifi > /etc/modules-load.d/autocar-wifi.conf
modprobe iwlwifi || true
sleep 5

install -m 755 -o root -g root "$DIR/wifi_keepalive.sh" "$BIN"
sed -i 's/\r$//' "$BIN"
cat > "$UNIT" <<EOF
[Unit]
Description=AutoCar: reconnect to the phone hotspot when Wi-Fi is down
After=NetworkManager.service
Wants=NetworkManager.service

[Service]
Environment=LANG=C.UTF-8
ExecStart=$BIN
Restart=always
RestartSec=5

[Install]
WantedBy=multi-user.target
EOF
systemctl daemon-reload
systemctl enable --now autocar-wifi

# 핫스팟 프로필 설정
found=0
for uuid in $(nmcli -t -f UUID,TYPE connection show | awk -F: '$2=="802-11-wireless"{print $1}'); do
    if [ "$(nmcli -g 802-11-wireless.ssid connection show "$uuid" 2>/dev/null || true)" = "$SSID" ]; then
        nmcli connection modify "$uuid" connection.autoconnect yes connection.autoconnect-priority 10 \
            connection.autoconnect-retries 0 connection.permissions "" 802-11-wireless.powersave 2
        echo "프로필 $uuid: 자동 연결·우선순위 10·재시도 무제한·절전 끔"
        found=1
    fi
done
[ $found = 1 ] || echo "주의: '$SSID' 프로필이 없습니다. 먼저 ~/hotspot_join.sh 로 한 번 연결하세요."

echo
systemctl --no-pager status autocar-wifi | head -5
echo "로그 보기: journalctl -u autocar-wifi -f"
