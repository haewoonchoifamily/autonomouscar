#!/bin/bash
# Wi-Fi 가 끊겨 있으면 휴대폰 핫스팟을 찾아 다시 연결합니다 (root 서비스로 계속 실행).
# 설치: sudo bash install_wifi_keepalive.sh   (systemd 서비스 autocar-wifi)
# 로그: journalctl -u autocar-wifi -f
#
# NetworkManager 의 자동 연결(autoconnect)은 몇 번 실패하거나 핫스팟이 늦게 켜지면 멈춰 있을 수 있어서,
# 이 스크립트가 CHECK_SEC 마다 확인해 직접 연결합니다.

SSID="${AUTOCAR_SSID:-해운의 S25 Edge}"
IFACE="${AUTOCAR_IFACE:-wlan0}"
CHECK_SEC=15

log() { echo "[wifi] $*"; }

# 이 SSID 로 저장된 연결 프로필 (UUID). 없으면 빈 값
profile_uuid() {
    nmcli -t -f UUID,TYPE connection show 2>/dev/null | while IFS=: read -r uuid type; do
        [ "$type" = "802-11-wireless" ] || continue
        s=$(nmcli -g 802-11-wireless.ssid connection show "$uuid" 2>/dev/null)
        if [ "$s" = "$SSID" ]; then echo "$uuid"; break; fi
    done
}

connected() {
    [ "$(nmcli -g GENERAL.STATE device show "$IFACE" 2>/dev/null | cut -d' ' -f1)" = "100" ]
}

warned=0
while true; do
    # Wi-Fi 카드(Intel 8265) 드라이버가 부팅 때 안 올라와 wlan0 자체가 없는 경우가 있음 -> 직접 올림
    if ! ip link show "$IFACE" >/dev/null 2>&1; then
        log "$IFACE 없음 -> Wi-Fi 드라이버(iwlwifi) 불러오기"
        modprobe iwlwifi 2>&1 | sed 's/^/[wifi] /'
        sleep 8
    fi
    if ! connected; then
        if [ "$(nmcli radio wifi)" != "enabled" ]; then
            log "Wi-Fi 가 꺼져 있음 -> 켬"
            nmcli radio wifi on
            sleep 3
        fi
        uuid=$(profile_uuid)
        if [ -z "$uuid" ]; then
            if [ $warned -eq 0 ]; then
                log "'$SSID' 연결 프로필이 없습니다. 한 번은 비밀번호를 넣어 연결해야 합니다 (hotspot_join.sh)."
                warned=1
            fi
        else
            nmcli device wifi rescan ifname "$IFACE" >/dev/null 2>&1
            sleep 3
            if nmcli -t -f SSID device wifi list ifname "$IFACE" 2>/dev/null | grep -qxF "$SSID"; then
                log "'$SSID' 보임 -> 연결 시도"
                if nmcli --wait 30 connection up uuid "$uuid" ifname "$IFACE" >/dev/null 2>&1; then
                    log "연결됨: $(nmcli -g IP4.ADDRESS device show "$IFACE" | head -1)"
                else
                    log "연결 실패 -> ${CHECK_SEC}초 뒤 다시"
                fi
            fi
        fi
    fi
    sleep $CHECK_SEC
done
