# AutoCar III 자율주행

> **v2 (`autocar_v2/`)** — 기존 `autocar_autonomous/` 는 그대로 두고 만든 새 버전입니다.
>
> - **주 카메라 = RealSense D455f 컬러** (640×360, 30 fps). 기존 300×300 CSI 카메라 대신 차선·레이저·AI·주행 화면에 씀.
>   RealSense 컬러가 없으면 자동으로 CSI 카메라로 돌아가고, `teleop.py --csi` 로 일부러 고를 수도 있음.
>   카메라가 수평으로 달려 있어 차선 영역은 영상 아래쪽(`ROI_TOP`~`ROI_BOTTOM` = 230~350 행, 약 0.4~1 m 앞).
>   설치 높이·화각(`CAM_*`)은 추정값이라 차에서 맞춰야 함. 기존 `Track_Model.h5`(CSI 영상으로 학습)는 시점이 달라 그대로는 맞지 않음.
> - **GPS (u-blox 7, `/dev/ttyACM0`)** — `gps.py` 가 NMEA(GGA·RMC·GSV)를 읽음. 조종 화면 **GPS 카드**에
>   위도·경도·속도·진행 방향·위성 수·HDOP·고도와 지나온 궤적을 표시. 휴대폰이 인터넷(모바일 데이터)에 연결돼 있으면
>   OpenStreetMap 지도 위에, 아니면 궤적만 그림. 위치는 `gps_log/날짜_시각.csv` 에 기록 (`GPS_LOG`). 끄기: `--no-gps`.
>   실내에서는 위성이 적어 오차가 수~수십 m — 하늘이 트인 곳에서 써야 함.
> - 차에는 `~/autocar_v2` 에 올림 (`deploy.ps1`). 실행하면 기존 원격 조종을 멈추고 v2 를 띄움 (하드웨어를 같이 쓰므로 하나만 실행).
>   부팅 때 자동 실행은 아직 기존 것 — v2 로 바꾸려면 crontab 의 `teleop_boot.sh` 경로를 `~/autocar_v2` 로.
>
> - **LiDAR 고침** — ① 부팅 중 udev 가 LiDAR 장치를 놓쳐 `/dev/ttyUSB0` 가 root 전용으로 남던 문제:
>   `sudo bash install_lidar_access.sh` 가 부팅 직후 규칙을 다시 적용하는 `autocar-serial-perms.service` 를 등록.
>   ② pop `getVectors()` 가 새 스캔을 기다리는 동안 GIL 을 잡아 LiDAR 를 켜면 제어 루프가 17 → 250 ms 로 느려지던 문제:
>   읽은 뒤 `LIDAR_READ_GAP_SEC`(0.08 s) 쉬도록 해서 LiDAR·RealSense·GPS 를 모두 켜도 약 19 ms (LiDAR 약 10 회/초).

한백전자 **AIoT AutoCar III** (매뉴얼 v1.1.1 『AutoCar3로 배우는 온디바이스 AI 프로그래밍』)에
기본으로 달린 카메라와 센서를 모두 써서 트랙을 자율주행하는 코드입니다.
매뉴얼의 `pop` 라이브러리(`Pilot.AutoCar`, `Camera`, `LiDAR.Rplidar`, `AI`)를 그대로 사용합니다.

| 센서 | 매뉴얼 | 이 코드에서의 역할 |
|---|---|---|
| 카메라 (300×300) | 8장 차선 검출, 10장 트랙 주행 | 차선 인식 → PID 조향. `Track_Model.h5`가 있으면 학습 모델 사용 |
| 전방 초음파 | 3장 `getUltrasonic()` | 전방 거리 (LiDAR와 칼만 필터로 융합) |
| 후방 초음파 | 4장 CAN 0x130 | 후진 회피 전에 뒤쪽이 비었는지 확인 |
| LiDAR (옵션) | 7장 회피 주행, 12장 센서 퓨전 | 주행 통로 거리 + 좌/우 여유 공간 → 회피 방향 결정 |
| 9축 센서 | 5장, 6장 자세 제어 | 차선을 잠깐 잃었을 때 yaw로 방향 유지 |
| CdS 조도 센서 | 3장 `getLight()` | 어두우면 전조등 켜기 |
| 배터리 | 3장 `getBattery()` | 전압이 낮으면 정지 |
| YOLO (옵션) | 11장 객체 탐지 | 보행자·신호등·정지/횡단보도/속도 표지판 대응 |

## 파일

```
autodrive.py    메인 프로그램 (판단 상태 머신)
config.py       모든 튜닝 값
lane.py         차선 검출 (OpenCV) / 트랙 모델 (Track_Follow_TF)
obstacle.py     LiDAR 스캔 분석(스레드) + 초음파 융합 칼만 필터
signs.py        YOLO 탐지 결과 → 교통 규칙
controller.py   조향 PID, 속도 결정, yaw 방향 유지
hardware.py     실제 차량(pop) / PC 시뮬레이터
calibrate.py    주행 전 점검·보정 도구
teleop.py       PC 브라우저 원격 조종 (웹 서버, 블루투스 옵션)
teleop_web.py   원격 조종 화면 (teleop.py·bt_remote.py 공용)
bt_remote.py    PC 에서 실행: 블루투스로 AutoCar 에 연결해 같은 화면을 띄움
assist.py       보조 주행: 기준선 추종, LiDAR 중앙 유지, 532nm 레이저 점 검출
teleop_boot.sh  AutoCar 부팅 시 teleop.py 자동 실행 (crontab @reboot)
teleop_screen.py AutoCar 화면용 메인 메뉴 (기어·배터리·접속 주소)
install_autostart.sh 부팅 자동 실행 설정 (teleop + 화면 메뉴)
deploy.ps1      PC 에서 실행: 코드를 LAN 케이블로 AutoCar 에 올리고 teleop 재시작
```

## 작업 방식: 코드는 유선으로, 조종은 핫스팟으로

| 할 일 | 연결 | 방법 |
|---|---|---|
| 코드 올리기 | PC ↔ AutoCar LAN 케이블 (`192.168.101.101`) | PC 에서 `deploy.ps1` |
| 원격 조종 | 휴대폰 핫스팟 (AutoCar 의 `wlan0`) | 같은 핫스팟의 휴대폰·PC 브라우저에서 `http://<wlan0 주소>:8080` |

```powershell
powershell -ExecutionPolicy Bypass -File deploy.ps1
```

`.py`·`.sh`·`README.md` 를 올리고 `teleop.py` 를 다시 시작한 뒤, 접속 주소(`eth0`, `wlan0`)를 보여 줍니다.
업로드만 하려면 `-NoRestart` 를 붙입니다.

- 부팅 자동 실행은 AutoCar 에서 한 번 `./install_autostart.sh` 로 설정합니다 (`--remove` 로 해제).
  켜지면 20초 뒤 `teleop.py` 가 실행되고(crontab `@reboot`), 바탕화면이 뜨면 AutoCar 화면에
  **메인 메뉴**(기어·배터리·접속 주소)가 나옵니다 (`teleop_screen.py`, Q/ESC 로 닫기).
  핫스팟은 꺼져 있어도 NetworkManager 가 계속 다시 연결을 시도합니다.
- **LiDAR 권한**: LiDAR 스위치가 회색이면(`/dev/ttyUSB0 에 접근할 수 없습니다`) AutoCar 에서 한 번
  `sudo bash install_lidar_access.sh` 를 실행하세요. USB-UART 드라이버(cp210x)를 부팅 때마다 불러오도록 등록하고,
  soda 를 dialout 그룹에 넣고, 깨진 udev 규칙을 고쳐 `/dev/ttyUSB0`(= `/dev/rplidar`)를 엽니다. 그다음 teleop 를 다시 시작.
  PC 에서는 `ssh -t soda@<차 주소> "sudo bash ~/autocar_autonomous/install_lidar_access.sh"` 처럼 차에서 실행되게 하세요.
- **핫스팟 자동 재연결**: AutoCar 에서 한 번 `sudo bash install_wifi_keepalive.sh` 를 실행하면 서비스
  `autocar-wifi` 가 부팅 때마다 시작되어, Wi-Fi 가 끊겨 있으면 15초마다 '해운의 S25 Edge' 를 찾아 연결합니다
  (NetworkManager 자동 연결이 멈춰 있을 때 대비). 같이 Wi-Fi 절전도 꺼서 연결이 덜 끊깁니다.
  로그 `journalctl -u autocar-wifi -f`, 제거 `sudo bash install_wifi_keepalive.sh --remove`.
- AutoCar 는 켜지면 20초 뒤 `teleop.py` 를 자동 실행합니다 (`teleop_boot.sh`, crontab `@reboot`).
  로그는 `~/autocar_autonomous/teleop.log`, 끄려면 `pkill -f "python3 -u teleop.py"`,
  자동 실행을 없애려면 `crontab -l | grep -v teleop_boot | crontab -`.
- `teleop.py` 가 카메라를 잡고 있으므로 `autodrive.py`·`calibrate.py`·Jupyter 를 쓰기 전에는 먼저 끄세요.
- 핫스팟 주소는 보통 그대로지만 바뀔 수 있습니다. 휴대폰 핫스팟 설정의 '연결된 기기' 나
  AutoCar 에서 `nmcli -g IP4.ADDRESS device show wlan0` 으로 확인합니다.
- AutoCar 를 처음 핫스팟에 연결할 때: `sudo nmcli --ask device wifi connect "<핫스팟 이름>"`
  (자동 연결은 NetworkManager 가 기억합니다)

## 주행 판단 순서

1. **배터리 부족** → 정지
2. **전방 장애물이 `STOP_DIST`(25cm) 이내** → 정지·부저.
   2초가 지나도 비키지 않고 LiDAR가 있으면: 후방 초음파로 뒤가 빈 것을 확인하고 후진 →
   `PASS` 상태에서 차선 안 빈 쪽으로 치우쳐 통과 → 장애물을 지나면 차선 중앙으로 복귀.
   LiDAR가 없으면 장애물이 치워질 때까지 기다립니다.
3. **사람·빨간불·정지 표지판** (YOLO 모델이 있을 때) → 정지. 정지 표지판은 3초 후 출발,
   횡단보도는 2초 정지, `sign30`/`sign50`은 속도 상한
4. **차선 주행** → PID 조향, 곡선·장애물 거리·표지판에 따라 감속.
   차선을 잃으면 yaw로 방향을 유지하며 저속, 2초 넘게 못 찾으면 정지(다시 보이면 자동 재출발)

## AutoCar에서 실행하기

이 폴더를 AutoCar(Jetson)에 복사한 뒤 터미널에서:

```bash
python3 calibrate.py
```

`calib_mask.jpg`에 차선만 하얗게 보이는지 확인하고, 아니면 `config.py`의
`LINE_COLOR`(`white`/`black`/`edge`), `WHITE_V_MIN`, `ROI_TOP/BOTTOM`을 조정합니다.
한 줄짜리 트랙이면 `LANE_MODE = 'center_line'`로 바꿉니다.

```bash
python3 calibrate.py --drive
```

앞뒤 1m 이상 빈 공간에서 실행합니다. 화면에 나온 `YAW_STEER_SIGN`, `STEER_TRIM`을 `config.py`에 적어 넣습니다.

```bash
python3 autodrive.py --dry-run --show
```

바퀴를 띄운 채로 조향만 확인합니다 (모터 정지). 손으로 차를 트랙 위에서 움직여 보며 조향 방향을 확인하세요.

```bash
python3 autodrive.py --show
```

실제 주행입니다. `Ctrl+C`(또는 영상 창에서 ESC)로 정지합니다. 처음에는 `--speed 30`처럼 느리게 시작하세요.

주요 옵션: `--no-lidar`, `--no-yolo`, `--no-model`, `--line-color`, `--lane-mode`, `--record run.avi`

- `Track_Model.h5`(매뉴얼 10장에서 학습)가 같은 폴더에 있으면 OpenCV 대신 자동으로 사용합니다.
- `tensorrt_demos/yolo/yolov4-tiny-custom.trt`(매뉴얼 11장)가 있으면 표지판 인식이 켜집니다.
  클래스 순서는 매뉴얼의 `obj.names`(person, deer, lightstop, … signstop)와 같아야 합니다.

## PC에서 직접 운전 (원격 조종)

AutoCar 에서 실행하면 웹 서버가 열리고, PC 브라우저에서 카메라 영상을 보며 운전할 수 있습니다.

```bash
python3 teleop.py            # LiDAR 도 쓰려면 --lidar, 최고 속도 제한은 --max-speed 50
```

PC 브라우저에서 `http://192.168.101.101:8080` 에 접속합니다 (AutoCar IP 가 다르면 그 주소).

- 조작: `↑`/`W` 전진, `↓`/`S` 후진, `←`/`A`·`→`/`D` 조향, `Space` 정지. 휴대폰에서는 화면 버튼을 누르고 있습니다.
- 키를 누르고 있는 동안만 움직입니다. 브라우저 창을 벗어나거나 연결이 0.5초 끊기면 자동으로 멈춥니다.
- **센서 켜기/끄기와 표시**: 화면의 스위치로 카메라·초음파·LiDAR 를 각각 켜고 끕니다.
  - 카메라: 영상과 초당 프레임·해상도. 끄면 영상 전송이 멈춰 Wi-Fi 대역폭이 줄어듭니다.
  - 초음파: 전방·후방 거리 막대 (빨간 선 = 정지 거리, 노랑 = 감속 거리).
  - LiDAR: 위에서 본 레이더 그림(위쪽이 정면, 누르면 1·2·4·8m 범위 전환), 좌·전방·우 거리, 초당 스캔 수.
    끄면 LiDAR 모터도 멈춥니다. 시작할 때 켜려면 `--lidar`.
  - 장애물 정지에 쓰는 센서(전방·후방: 초음파 또는 LiDAR)가 모두 꺼지면 화면에 경고가 뜹니다.
- **기어 P / D**: 켜지면 항상 **P(주차)** 입니다. P 에서는 키·기울기·자동 주행·블루투스 어떤 명령도 차를 움직이지 못합니다.
  운전하려면 D 를 누릅니다. P 는 어느 기기에서든 언제나 걸 수 있습니다.
- **주행 모드**
  - 수동: 키·버튼 또는 **기울기**(메뉴의 '조작' 에서 선택). 기울기는 휴대폰을 앞/뒤로 기울이면 전진/후진,
    좌/우로 기울이면 조향하며, '누르고 있는 동안' 버튼을 누를 때만 움직입니다. '지금 자세를 기준으로' 로 영점,
    방향이 반대면 '앞뒤 반대'·'좌우 반대'. **휴대폰 브라우저는 https 에서만 기울기 센서를 허용**하므로
    `https://<AutoCar 주소>:8443` 으로 접속하세요 (자체 서명 인증서 경고 → '고급 → 계속').
  - 자동(일반): 규칙 기반(OpenCV·LiDAR). 카메라에 **가운데 기준선**이 보이면 따라가고, 안 보이면
    **LiDAR 로 좌우 벽 사이 가운데**를 유지합니다. `출발` 버튼(또는 Enter)으로 시작·정지.
  - AI 주행: 매뉴얼 10장에서 학습한 **`Track_Model.h5`** 가 카메라 영상에서 조향을 예측합니다.
    파일을 `teleop.py` 와 같은 폴더에 두면 버튼이 켜집니다 (없으면 회색). 모델은 별도 프로세스에서 돌아 teleop 를 멈추지 않으며, 처음 고를 때 TensorFlow 를 불러오느라
    수십 초 걸리고, 그동안 차는 서 있습니다. 추론은 별도 스레드라 감속·정지 판단은 늦어지지 않으며,
    예측이 0.5초(`AI_MAX_AGE`)보다 오래되면 멈춥니다. 시뮬레이션 시험: `python teleop.py --sim --sim-line --sim-ai`.
  - 레이저 추적: **532nm 녹색 레이저 포인터 점**을 바닥에 비추면 그 점까지 가서 멈춥니다 (점이 화면 아래 88% 에
    오거나 앞에 장애물이 25cm 안이면 도착). 다음 목표는 다시 `출발`.
  - **깊이 카메라 Intel RealSense D455f** (USB3): 조종 화면의 '깊이 카메라' 카드에 컬러와 깊이(색: 빨강 멀리 ~ 파랑 가까이,
    검정 = 측정 안 됨)를 나란히 보여 주고, 가운데 흰 상자 안의 가장 가까운 거리를 '앞 거리'로 표시합니다.
    librealsense 가 없어 컬러는 OpenCV, 깊이(Z16, mm)는 `v4l2_raw.py` 로 V4L2 를 직접 읽습니다 (424x240, 약 16 fps).
    장치는 시작할 때 자동으로 찾고(`find_realsense`), 스위치로 끌 수 있습니다 (`--no-depth` 로 아예 안 씀).
    그림은 누군가 볼 때만 만들어 CPU 를 아낍니다. 앞 거리는 **장애물 정지(25 cm)와 1 m 감속에도** 씁니다
    (초음파·LiDAR·깊이 카메라 중 가장 가까운 값). D455 는 약 45 cm 보다 가까우면 거리를 못 재므로, 90 cm 안에 있던 물체가
    측정 불가로 바뀌면 '너무 가까움' 으로 보고 정지하며, 후진해서 다시 거리가 잡힐 때까지 유지합니다
    ('장애물 정지 끄기' 로 무시 가능). 정지에 쓰지 않으려면 `config.DEPTH_STOP_USE = False`.
  - **깊이 주행** (`depth_nav.py`): 이 모드를 고르면 **초음파·카메라·LiDAR 를 끄고 RealSense 깊이 카메라만으로**
    장애물을 피해 주행합니다 (다른 모드로 바꾸면 센서가 원래대로 돌아옴). 깊이 영상을 3차원 점으로 바꾸고, 바닥 높이를
    스스로 추정해 바닥에서 4~45 cm 높이의 점만 장애물로 봅니다. 앞쪽 -35°~+35° 방향마다 차 폭 통로의 여유 거리를 재서
    여유가 길고 정면에 가까운 방향으로 조향하고(PID 대상 '깊이 주행'), 여유가 짧을수록 감속, 어느 방향도 35 cm 이상
    비어 있지 않으면 정지합니다. 깊이 영상 위에 방향별 여유(초록·주황·빨강)와 고른 방향(흰 화살표)이 그려지고,
    주행 화면에도 깊이 장애물 점이 나옵니다. 시뮬레이션: `python teleop.py --sim --sim-depth --sim-walls 0.5 --sim-obstacle 1.5`.
  - **먼 거리 웹캠** (`far_view.py`, USB 웹캠 `/dev/video1`, 640x480): 차 앞에서 거의 수평으로 멀리 보며
    약 0.5~4 m 앞의 가운데 기준선을 찾습니다. 가까운 곳에서 선을 잡아 바닥 좌표에서 선을 따라가므로 급한 곡선도 놓치지 않고,
    한쪽에만 다른 선이 있으면 옆 차선으로 보고 무시합니다. 자동·AI 주행에서
    ① **앞에 곡선이 보이면 미리 감속** (곡률 0.1/m 이상부터, 최대 55% 까지)
    ② **가까운 카메라가 기준선을 놓치면** 먼 기준선의 1 m 앞 주시점으로 조향 (pure pursuit, PID 대상 '웹캠 먼 기준선').
    조종 화면의 '웹캠 (먼 거리)' 에 분석 결과(노란 선 = 검사 구간, 빨강 = 따라간 선, 파란 원 = 주시점)가 보이고,
    주행 화면에는 초록 점선으로 그려집니다. **기본은 꺼짐** (차가 느려져서). 쓰려면 `teleop.py --webcam`
    또는 `config.USE_WEBCAM = True`.
    거리가 맞으려면 `config.py` 의 `WEBCAM_HEIGHT_CM`·`WEBCAM_PITCH_DEG`·`WEBCAM_HFOV_DEG`·`WEBCAM_X_CM` 을 재서 넣으세요
    (지금은 추정값). 가까운 기준선을 따라갈 때 먼 곡선 방향을 미리 더하는 `K_FAR_FF` 는 시뮬레이션에서 오차를 키워 꺼 두었습니다.
  - **주행 화면**: 차 뒤에서 내려다본 그림에 **가려는 경로(파란 띠와 화살표)**, LiDAR 점(보라), 장애물 상자를 그립니다.
    경로는 지금 조향값으로 계산한 원호이고, 경로 위에 물체가 있으면 그 앞에서 끝나며 거리에 따라
    빨강(정지 거리)·주황(1m 감속 구역)·노랑(먼 곳), 경로 밖 물체는 회색입니다. LiDAR 가 꺼져 있으면 초음파 거리로
    상자를 그립니다. '카메라에 경로' 를 켜면 카메라 영상 위에도 경로를 겹쳐 그리고, LiDAR 레이더에도 표시됩니다.
    경로가 실제 바퀴 자국과 겹치려면 `config.py` 의 `MAX_STEER_DEG`·`WHEELBASE_CM`·`CAR_WIDTH_CM`·`CAM_*`
    (카메라 높이·숙인 각도·화각) 을 차에서 재서 맞추세요. 지금 값은 추정치입니다.
  - **조향 PID**: 자동·레이저·AI 주행의 조향은 PID 로 정합니다. 오차(-1~1)는 기준선 가로 위치, LiDAR 좌우 벽 거리 차,
    레이저 점 가로 위치, AI 예측점 가로 위치이고, 출처마다 게인이 따로 있습니다 (`config.PID_GAINS`).
    화면 설정의 **'조향 PID'** 에서 Kp·Ki·Kd 를 바꾸면 바로 적용되고 차의 `pid_gains.json` 에 저장됩니다.
    주행 중에는 P·I·D 각 항과 조향값이 보입니다. 튜닝 순서: Ki·Kd 를 0 으로 두고 Kp 를 흔들리기 직전까지 올림
    → Kd 로 흔들림을 줄임 → 한쪽으로 계속 치우치면 Ki 를 조금.
  - 어느 모드에서든 **LiDAR 로 전진 중 전방, 후진 중 후방 1m 안에 물체가 있으면 속도 50%** 로 줄이고(정지 준비),
    25cm 안이면 멈춥니다. 속도 50% 가 `MIN_SPEED`(25) 보다 낮으면 25 로 달립니다.
  - '수동에서도 영상 분석 표시' 를 켜면 기준선·레이저 검출 결과가 영상 위에 그려집니다.
- **여러 기기**: 한 번에 한 기기만 운전합니다. 다른 기기는 '보기 전용' 이고, 운전 중인 기기가 2초 동안 멈춰 있으면
  다른 기기가 운전을 시작할 수 있습니다. **정지 버튼·Space 는 어느 기기에서나 바로 멈춥니다.**
- **시스템 종료**: 화면 아래 버튼 → 확인하면 P 로 바꾸고 AutoCar(Jetson) 전원을 끕니다.
- 설정값: `config.py` 의 '원격 조종 보조 주행' 부분 (감속 거리·레이저 색 기준·중앙 유지 이득 등).
  `LIDAR_REAR_OFFSET_CM`(LiDAR~뒤 범퍼)은 차에서 재서 맞추세요.
- 전방 25cm(`STOP_DIST`) 안에 장애물이 있으면 전진, 후방 25cm(`REAR_MIN_DIST`) 안이면 후진이 막힙니다.
  화면의 '장애물 정지 끄기' 로 해제할 수 있지만 충돌에 주의하세요.
- `autodrive.py` 나 Jupyter 노트북이 카메라를 쓰고 있으면 먼저 종료하세요.
- PC 시뮬레이션: `python teleop.py --sim` 후 `http://127.0.0.1:8080`

### 블루투스로 연결하기 (LAN 케이블 없이)

PC 에서 `bt_remote.py` 가 블루투스(RFCOMM 채널 22)로 AutoCar 에 붙고, 같은 조종 화면을
PC 의 `http://127.0.0.1:8080` 에 띄웁니다. 영상은 저화질로 초당 10장 정도, 응답은 약 0.1초입니다.
Windows 는 Python 3.9 이상이 필요합니다 (추가 설치 없음).

**처음 한 번: 페어링**

1. AutoCar 에서 `python3 teleop.py --bt-pair` (2분 동안 페어링을 받습니다)
2. PC 의 설정 → Bluetooth 및 장치 → 장치 추가 → Bluetooth 에서 AutoCar 이름을 고릅니다
   (`teleop.py` 가 화면에 이름을 알려 줍니다. `hciconfig -a` 의 `Name` 과 같음)

**운전할 때**

```bash
python3 teleop.py --bluetooth            # AutoCar 에서
```

```bash
python bt_remote.py 40:1C:83:42:B4:FD    # PC 에서 (AutoCar 의 BT 주소: AutoCar 에서 hciconfig 의 'BD Address')
```

그다음 PC 브라우저에서 `http://127.0.0.1:8080` 에 접속합니다.

- **페어링된 PC 만** 조종할 수 있습니다. 다른 기기의 연결은 거부하고, 페어링은 `--bt-pair` 동안에만 열립니다.
- 블루투스가 끊기면 AutoCar 는 0.5초 안에 멈추고, PC 는 자동으로 다시 연결합니다 (Windows 는 30초쯤 걸릴 수 있음).
- 화면 왼쪽 위에 `블루투스 120ms` 처럼 지연 시간이 보입니다.
- `--bluetooth` 로 실행해도 LAN 웹 화면(`http://192.168.101.101:8080`)은 그대로 쓸 수 있습니다.
- 블루투스 없이 시험: `python teleop.py --sim --port 8092 --bt-tcp 8093` 과
  `python bt_remote.py --tcp 127.0.0.1:8093`

## PC에서 시뮬레이션

`pop` 없이 판단 로직을 시험할 수 있습니다 (OpenCV와 numpy 필요).

```bash
python autodrive.py --sim --duration 30 --obstacle 4 --show
```

`--obstacle 4`는 4m 지점 차선 위에 장애물을 놓습니다. 끝나면 주행거리·최대 차선 이탈·충돌 여부가 출력됩니다.
시뮬레이터는 판단 로직 점검용의 단순한 모델이라, 실제 차량에서는 반드시 `config.py` 값을 다시 맞춰야 합니다.

## LiDAR 권한 설정 (한 번만)

`/dev/ttyUSB0`(RPLIDAR)가 root 전용이면 pop 의 LiDAR 라이브러리가 예외 없이 프로세스를 종료시킵니다.
그래서 코드는 접근 권한이 없으면 LiDAR 를 건너뛰고 초음파만 사용합니다.
LiDAR 를 쓰려면 AutoCar 에서 한 번 실행하세요 (재부팅 후에도 유지):

```bash
echo 'KERNEL=="ttyUSB*", MODE="0666"' | sudo tee /etc/udev/rules.d/99-rplidar.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
```

## 실차에서 꼭 확인할 것

- **LiDAR 각도 방향**: `calibrate.py`를 실행하고 차 오른쪽에 손을 대 보세요. "우" 값이 줄지 않으면 `LIDAR_CLOCKWISE = False`
- **초음파 반환값**: 매뉴얼 출력 `[172, 14]`를 [전방, 후방]으로 해석했습니다
- **YOLO 박스 좌표**: 매뉴얼 예제처럼 -1~1 정규화 좌표로 가정했습니다
- **CdS 방향**: 값이 작을수록 어두운지 확인 (`DARK_WHEN_BELOW`, `DARK_LIGHT_LEVEL`)
- PID 값(`KP`, `KD`)과 속도는 트랙 폭·곡률에 맞게 조정하세요. 차가 좌우로 흔들리면 `KP`를 낮추고 `KD`를 높입니다
