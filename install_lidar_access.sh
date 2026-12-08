#!/bin/bash
# LiDAR(/dev/ttyUSB0) 를 soda 사용자가 쓸 수 있게 합니다 (한 번만, sudo 필요).
#   sudo bash install_lidar_access.sh
#
# 원인: /dev/ttyUSB0 가 root:dialout 0660 인데 soda 는 dialout 그룹이 아니고,
#       /etc/udev/rules.d/99-rplidar.rules 는 문법이 깨져 있어(따옴표 짝 안 맞음) 적용되지 않습니다.
# 하는 일
#  0) cp210x 드라이버를 지금 불러오고 부팅 때마다 불러오도록 등록 (없으면 /dev/ttyUSB0 가 안 생김)
#  1) soda 를 dialout 그룹에 추가 (재부팅 후에도 유지)
#  2) 깨진 99-rplidar.rules 를 고침 (CP2102 USB-UART = RPLIDAR 를 0666 으로)
#  3) udev 규칙을 다시 읽고 지금 장치에도 적용
#  4) 부팅 직후 한 번 더 적용하는 서비스 등록 — 부팅 중 udev 가 장치 이벤트를 놓쳐
#     /dev/ttyUSB0 가 root 전용(0600)으로 남는 일이 있음 (2026-12-08 확인)
set -e
[ "$(id -u)" = "0" ] || { echo "sudo 로 실행하세요: sudo bash $0"; exit 1; }
USER_NAME="${SUDO_USER:-soda}"

# 0) USB-UART 드라이버: 부팅 때 가끔 자동으로 안 올라와 /dev/ttyUSB0 자체가 없음 -> 지금 올리고 매 부팅 올리도록
echo cp210x > /etc/modules-load.d/autocar-lidar.conf
modprobe cp210x || true
sleep 2
echo "0) cp210x 드라이버 불러옴 (부팅 때마다 자동)"

usermod -aG dialout "$USER_NAME"
echo "1) $USER_NAME 을 dialout 그룹에 추가"

RULE=/etc/udev/rules.d/99-rplidar.rules
[ -f "$RULE" ] && [ ! -f "$RULE.bak" ] && cp "$RULE" "$RULE.bak"
cat > "$RULE" <<'EOF'
# RPLIDAR (Silicon Labs CP2102 USB-UART) - 모든 사용자 읽기/쓰기, /dev/rplidar 링크
KERNEL=="ttyUSB*", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE="0666", SYMLINK+="rplidar"
EOF
echo "2) $RULE 고침 (이전 파일: $RULE.bak)"

udevadm control --reload-rules
udevadm trigger --subsystem-match=tty --action=add
sleep 1
echo "3) 규칙 적용:"
ls -l /dev/ttyUSB* /dev/rplidar 2>&1

# 4) 부팅 때 udev 가 놓친 장치에 규칙을 다시 적용 (teleop 자동 실행보다 먼저 끝남)
UNIT=/etc/systemd/system/autocar-serial-perms.service
cat > "$UNIT" <<'UNIT_EOF'
[Unit]
Description=AutoCar: re-apply udev rules to USB serial devices (LiDAR) after boot
After=systemd-udev-trigger.service systemd-udev-settle.service
Wants=systemd-udev-trigger.service

[Service]
Type=oneshot
ExecStartPre=/bin/sleep 3
ExecStart=/bin/udevadm trigger --subsystem-match=tty --action=add
ExecStart=/bin/udevadm settle --timeout=10

[Install]
WantedBy=multi-user.target
UNIT_EOF
systemctl daemon-reload
systemctl enable autocar-serial-perms.service
echo "4) 부팅 때 권한 다시 적용 서비스 등록: $UNIT"
