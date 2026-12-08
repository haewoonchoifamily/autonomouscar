# PC -> AutoCar 코드 업로드 (LAN 케이블) 후 원격 조종 다시 시작
# (v2: RealSense 컬러를 주 카메라로, GPS 추가. 차의 ~/autocar_v2 에 올림. 기존 ~/autocar_autonomous 는 그대로)
#
#   powershell -ExecutionPolicy Bypass -File deploy.ps1            # 업로드 + teleop 재시작
#   powershell -ExecutionPolicy Bypass -File deploy.ps1 -NoRestart # 업로드만
#   powershell -ExecutionPolicy Bypass -File deploy.ps1 -CarHost 10.159.212.206   # 같은 핫스팟(Wi-Fi)으로
#
# 업로드는 유선(192.168.101.101), 조종은 같은 핫스팟의 휴대폰·PC 브라우저에서 합니다.
# 처음 한 번 SSH 키 등록이 필요합니다 (README 'AutoCar에 코드 올리기' 참고).
param(
    [string]$CarHost = '192.168.101.101',
    [string]$User = 'soda',
    [switch]$NoRestart
)
$ErrorActionPreference = 'Stop'
Set-Location $PSScriptRoot
$target = "$User@$CarHost"

Write-Host "[deploy] $CarHost 연결 확인..."
$probe = New-Object Net.Sockets.TcpClient
if (-not $probe.ConnectAsync($CarHost, 22).Wait(10000)) {     # 핫스팟(Wi-Fi)은 응답이 느릴 수 있음
    Write-Host "[deploy] AutoCar($CarHost)에 연결할 수 없습니다. LAN 케이블(또는 같은 핫스팟 연결)과 전원을 확인하세요." -ForegroundColor Red
    exit 1
}
$probe.Close()

$files = @(Get-ChildItem -File -Include *.py, *.sh, README.md -Path (Join-Path $PSScriptRoot '*')).Name
ssh -o BatchMode=yes $target 'mkdir -p ~/autocar_v2'
Write-Host "[deploy] 업로드: $($files -join ', ')"
scp -O -q -o BatchMode=yes $files "${target}:autocar_v2/"
if ($LASTEXITCODE -ne 0) { Write-Host '[deploy] 업로드 실패' -ForegroundColor Red; exit 1 }

# Windows 에서 CRLF 로 바뀐 셸 스크립트를 LF 로 되돌리고 실행 권한 부여
ssh -o BatchMode=yes $target 'cd ~/autocar_v2 && for f in *.sh; do tr -d ''\r'' < $f > $f.tmp && mv $f.tmp $f && chmod +x $f; done'

if ($NoRestart) { Write-Host '[deploy] 완료 (teleop 재시작 안 함)'; exit 0 }

Write-Host '[deploy] teleop 재시작...'
ssh -o BatchMode=yes $target 'cd ~/autocar_v2 && (setsid ./teleop_boot.sh --now > /dev/null 2>&1 < /dev/null &) && for i in $(seq 1 45); do sleep 1; grep -aq http teleop.log 2>/dev/null && break; done; grep -a -E ''http|오류|Error'' teleop.log'
Write-Host '[deploy] 완료. 같은 핫스팟의 휴대폰·PC 브라우저에서 위 wlan0 주소로 접속하세요.' -ForegroundColor Green
