# -*- coding: utf-8 -*-
"""
AutoCar III 자율주행 설정값.

모든 튜닝 값을 한 곳에 모았습니다. 트랙/조명/차량 개체마다 값이 달라지므로
처음에는 calibrate.py 로 카메라 ROI·조향 방향을 확인한 뒤 조정하세요.
(Jetson 의 Python 3.6 에서도 동작하도록 dataclass 를 쓰지 않았습니다.)
"""


class Config(object):
    # ------------------------------------------------------------------ 카메라
    # v2: 주 카메라는 RealSense D455f 컬러 (기존 300x300 CSI 카메라 대신). 없으면 CSI 로 자동 전환
    CAMERA_SOURCE = 'realsense'  # 'realsense' 또는 'csi'
    RS_COLOR_W = 640            # D455 컬러: 424x240, 480x270, 640x360, 640x480, 848x480, 1280x720 ...
    RS_COLOR_H = 360            # 깊이(424x240)와 같은 16:9
    RS_COLOR_FPS = 30
    CSI_W = 300                 # 예비 CSI 카메라 (매뉴얼 Camera(300, 300))
    CSI_H = 300
    CAM_W = RS_COLOR_W          # 영상 분석에 쓰는 크기 (시뮬레이터도 이 크기로 그림)
    CAM_H = RS_COLOR_H
    # 차선을 볼 영역 (행). 수평으로 단 카메라라 지평선이 가운데(180) 쯤 -> 아래쪽 약 0.4~1 m 바닥
    ROI_TOP = 230
    ROI_BOTTOM = 350

    # ------------------------------------------------------------------ 차선 검출
    # 'white' : 어두운 바닥 위 흰색 테이프/차선
    # 'black' : 밝은 바닥 위 검정 테이프
    # 'edge'  : 매뉴얼 change() 방식 (Canny + 팽창), 색에 무관
    LINE_COLOR = 'white'
    # 'two_lines'   : 좌/우 두 차선 사이를 주행
    # 'center_line' : 한 줄(중앙선)을 따라 주행
    LANE_MODE = 'two_lines'
    WHITE_S_MAX = 60            # HSV 채도 상한 (흰색은 채도가 낮음)
    WHITE_V_MIN = 170           # HSV 명도 하한
    BLACK_V_MAX = 70            # 검정 테이프 명도 상한
    CANNY_LOW = 50              # 매뉴얼 edge_detector 값
    CANNY_HIGH = 150
    SCAN_ROWS = 10              # ROI 안에서 가로로 훑어볼 행 수
    MIN_RUN_PX = 3              # 이보다 얇은 픽셀 덩어리는 잡음으로 무시
    MAX_RUN_PX = 170            # 이보다 넓으면 차선이 아니라 바닥 반사 등으로 간주
    LANE_WIDTH_BOTTOM = 0.85    # ROI 맨 아래 행에서의 차선 폭 (영상 폭 대비 비율, 초기값)
    LANE_WIDTH_TOP = 0.55       # ROI 맨 위 행에서의 차선 폭 (원근 때문에 더 좁음)
    LOOKAHEAD = 0.45            # 목표점을 잡을 행 위치 (0=ROI 아래, 1=ROI 위)
    MIN_CONFIDENCE = 0.3        # 차선을 찾은 행의 비율이 이보다 낮으면 '차선 잃음'

    # 학습된 트랙 모델 (매뉴얼 10장, AI.Track_Follow_TF). 파일이 있으면 OpenCV 대신 사용
    TRACK_MODEL = 'Track_Model.h5'

    # ------------------------------------------------------------------ 조향 제어 (PID)
    KP = 0.9
    KI = 0.0
    KD = 0.25
    K_HEADING = 0.35            # 차선 기울기(진행 방향 오차) 보정 이득
    STEER_RATE = 0.25           # 한 주기당 최대 조향 변화량 (급조향 방지)
    STEER_TRIM = 0.0            # 휠 얼라인먼트 보정 (매뉴얼 6.2). calibrate.py 결과 입력

    # ------------------------------------------------------------------ 속도 (0~99)
    CRUISE_SPEED = 40
    MIN_SPEED = 25              # 이보다 느리면 모터가 멈출 수 있음
    CURVE_SLOWDOWN = 0.4        # |steer|=1 일 때 속도를 40% 줄임
    LOST_SPEED = 25             # 차선을 잃었을 때 속도

    # ------------------------------------------------------------------ 장애물 (cm)
    STOP_DIST = 25              # 이보다 가까우면 즉시 정지
    SLOW_DIST = 60              # 이보다 가까우면 감속 시작
    CLEAR_HYST = 10             # 정지 해제 히스테리시스
    REAR_MIN_DIST = 25          # 후진 가능한 최소 후방 거리
    ULTRA_MIN = 10              # 매뉴얼: 초음파 측정 범위 10~180 cm
    ULTRA_MAX = 180

    USE_LIDAR = True            # LiDAR(옵션)가 없으면 자동으로 초음파만 사용
    LIDAR_PORT = '/dev/ttyUSB0' # pop.LiDAR.Rplidar 기본 포트
    LIDAR_OFFSET_CM = 24        # 매뉴얼 12장: LiDAR 값에서 24cm 를 빼서 범퍼 기준 거리로 환산
    LIDAR_CLOCKWISE = True      # RPLIDAR 는 시계방향으로 각도 증가 (90° = 오른쪽)
    LIDAR_FRONT_HALF = 30       # 전방 섹터: ±30° (매뉴얼 센서 퓨전 예제). 좌/우 판단용
    LIDAR_CORRIDOR_CM = 15      # 주행 통로 반폭 (차체 반폭 + 여유). 이 안의 물체만 '전방 장애물'
    LIDAR_SIDE_FROM = 30        # 좌/우 섹터: 30° ~ 90°
    LIDAR_SIDE_TO = 90
    LIDAR_READ_GAP_SEC = 0.08   # 스캔을 읽은 뒤 쉬는 시간 (pop getVectors 가 기다리는 동안 GIL 을 잡음)
    LIDAR_STALE_SEC = 1.0       # 이보다 오래된 스캔은 사용하지 않음

    # 센서 퓨전 (매뉴얼 12장 칼만 필터 값)
    FUSION_Q = 0.56
    FUSION_R_LIDAR = 0.236
    FUSION_R_ULTRA = 0.323
    FUSION_GATE_CM = 15         # 두 센서 차이가 이보다 크면 가까운 값을 신뢰 (안전 우선)

    # ------------------------------------------------------------------ 회피 주행
    AVOID_ENABLE = True         # LiDAR 가 있을 때만 동작
    BLOCK_WAIT_SEC = 2.0        # 막힌 뒤 이 시간 동안 기다렸다가 회피 시작
    REVERSE_SEC = 1.0           # 최대 후진 시간 (전방이 SLOW_DIST 만큼 비면 더 빨리 끝남)
    AVOID_SPEED = 30
    PASS_SEC = 3.0              # 후진 후 장애물 옆을 지나가는 동안 차선 중앙에서 비켜 주행
    PASS_BIAS = 0.5             # 그때 목표점을 옮기는 양 (offset 단위, 1=화면 반폭)
    NUDGE_GAIN = 0.5            # 감속 구간에서 더 빈 쪽으로 살짝 비켜가는 이득

    # ------------------------------------------------------------------ 차선 잃음
    LOST_TIMEOUT_SEC = 2.0      # 이 시간 동안 차선을 못 찾으면 정지
    USE_HEADING_HOLD = True     # 차선을 잃었을 때 9축 센서 yaw 로 방향 유지
    K_YAW = 0.03                # yaw 오차(도) -> 조향
    YAW_STEER_SIGN = 1          # 우회전 시 yaw 가 증가하면 1, 감소하면 -1 (calibrate.py)

    # ------------------------------------------------------------------ 객체 탐지 (YOLO, 매뉴얼 11장)
    YOLO_MODEL = 'tensorrt_demos/yolo/yolov4-tiny-custom.trt'
    YOLO_EVERY = 3              # N 프레임마다 한 번 탐지 (처리량 확보)
    YOLO_CLASSES = ['person', 'deer', 'lightstop', 'lightwait', 'lightgo', 'lightturn',
                    'signcross', 'sign50', 'sign30', 'signturn', 'signstop']
    SIGN_STOP_SEC = 3.0         # 정지 표지판에서 정지 시간
    CROSS_STOP_SEC = 2.0        # 횡단보도에서 정지 시간
    SIGN_COOLDOWN_SEC = 8.0     # 같은 표지판에 다시 반응하지 않는 시간
    SPEED_LIMIT_30 = 30         # 매뉴얼 예제: sign30 -> forward(30)
    SPEED_LIMIT_50 = 35         # 매뉴얼 예제: sign50 -> forward(35)
    SPEED_LIMIT_SEC = 15.0

    # ------------------------------------------------------------------ 기타 센서
    BATTERY_LOW_V = 10.8        # 이하이면 경고 후 정지
    DARK_LIGHT_LEVEL = 300      # CdS 값이 이 기준보다 어두우면 전조등 켬 (환경에 맞게)
    DARK_WHEN_BELOW = True      # CdS 값이 작을수록 어두우면 True (회로에 따라 반대일 수 있음)
    AUX_SENSOR_PERIOD = 1.0     # 배터리/조도 확인 주기(초)

    LOOP_HZ = 20

    # ------------------------------------------------------------------ 원격 조종 보조 주행 (teleop.py)
    # 1 m 감속: LiDAR 로 전진 중 전방, 후진 중 후방에 물체가 있으면 속도를 줄이고 정지를 준비
    SLOW_ZONE_CM = 100
    SLOW_ZONE_FACTOR = 0.5      # 감속 비율. 결과가 MIN_SPEED 보다 작으면 MIN_SPEED 로 달림
    LIDAR_REAR_OFFSET_CM = 12   # LiDAR 중심에서 뒤 범퍼까지 (차에서 재서 맞추세요)
    LIDAR_MIN_RANGE_CM = 12     # 이보다 가까운 점은 차체에 맞은 반사로 보고 무시

    # LiDAR 중앙 유지: 좌우 여유 공간이 같아지도록 조향
    CENTER_RANGE_CM = 150       # 좌우 벽이 모두 이 거리 안이면 가운데로
    CENTER_WALL_CM = 50         # 한쪽만 이 거리 안이면 그 벽에서 멀어지도록
    K_CENTER = 1.2              # (우 - 좌) / (우 + 좌) -> 조향
    CENTER_STEER_MAX = 0.6

    # 카메라 기준선(가운데 선) 추종: lane.py 의 center_line 방식과 LINE_COLOR 를 사용
    LINE_MIN_CONF = 0.4         # 기준선을 찾은 정도가 이보다 낮으면 LiDAR 중앙 유지로 전환
    LINE_ACQUIRE_OFFSET = 0.3   # 처음 잡을 때 기준선이 화면 가운데에서 이 범위(-1~1) 안이어야 함

    # 레이저 점 (532nm 녹색 레이저 포인터)
    LASER_G_MIN = 150           # 녹색 채널 하한
    LASER_GREEN_MARGIN = 50     # G 가 R·B 보다 이만큼 커야 녹색으로 봄
    LASER_MIN_AREA = 2          # 점 크기 (픽셀 수)
    LASER_MAX_AREA = 1500       # 이보다 큰 녹색 물체는 레이저 점이 아님
    LASER_CONFIRM_FRAMES = 2    # 연속 이 프레임 이상 보여야 점으로 인정 (반짝임 잡음 제거)
    LASER_HOLD_SEC = 0.4        # 점이 잠깐 사라져도 이 시간 동안은 마지막 위치 유지
    LASER_ARRIVE_Y = 0.88       # 점이 영상 아래쪽 이 비율보다 내려오면 도착
    LASER_NEAR_Y = 0.65         # 이보다 아래면 가까워진 것으로 보고 속도를 줄임
    LASER_NEAR_FACTOR = 0.6
    K_LASER = 1.0               # 점의 가로 위치(-1~1) -> 조향

    # ---------------- AI 주행 (학습 모델, ai_drive.py)
    K_AI = 1.0                  # 모델이 예측한 조향(-1~1)에 곱하는 값
    AI_MAX_AGE = 0.5            # 이보다 오래된 예측은 쓰지 않음 (초) -> 차가 멈춤
    AI_LOAD_TIMEOUT = 240       # 모델 프로세스가 이 시간 안에 준비되지 않으면 오류 (TensorFlow 로딩이 느림)
    AI_INFER_TIMEOUT = 3.0      # 한 프레임 예측이 이보다 오래 걸리면 오류로 보고 멈춤

    # ---------------- 보조 주행 조향 PID (teleop: 자동·레이저·AI). 오차는 모두 -1~1 (+ 면 목표가 오른쪽)
    #   line  : 카메라 기준선의 가로 위치 (+ 기울기는 K_HEADING 으로 앞먹임)
    #   lidar : (우 - 좌) / (우 + 좌) 벽 거리 차이, 한쪽 벽만 있으면 그 벽에서 떨어진 정도
    #   laser : 레이저 점의 가로 위치 / ai : 모델이 예측한 목표점의 가로 위치
    # 웹 화면 '조향 PID' 에서 바꾸면 pid_gains.json 에 저장되어 다음 실행에도 쓰입니다.
    PID_GAINS = {               # [Kp, Ki, Kd]
        'line': [0.9, 0.05, 0.12],
        'lidar': [1.2, 0.05, 0.15],
        'laser': [1.0, 0.0, 0.10],
        'ai': [1.0, 0.0, 0.10],
        'far': [2.5, 0.0, 0.05],
        'depth': [1.0, 0.0, 0.08],  # 깊이 주행: 고른 방향(도 / DEPTH_DIR_MAX_DEG)    # 웹캠 먼 기준선의 전방 주시점 (pure pursuit 조향이 오차)
    }
    PID_I_LIMIT = 0.5           # 적분 누적 한계 (오차·초)
    PID_D_ALPHA = 0.4           # 미분 저역통과 (0~1, 작을수록 부드러움)

    # ---------------- 깊이 카메라 Intel RealSense D455f (USB3). librealsense 없이 V4L2 로 직접 읽음
    USE_DEPTH_CAM = True
    DEPTH_W = 424               # 컬러·깊이 모두 이 크기 (CPU 부담을 줄이려고 작게)
    DEPTH_H = 240
    DEPTH_FPS = 15
    DEPTH_FRONT_ROWS = (0.25, 0.62)   # 앞 거리를 잴 영역: 영상 높이 비율 (아래쪽 바닥이 들어가지 않게)
    DEPTH_FRONT_COLS = (0.33, 0.67)   # 가로 가운데 1/3
    DEPTH_MAX_MM = 6000         # 표시 색 범위
    # 정지·감속에도 사용: D455 는 약 45 cm 보다 가까우면 거리를 못 잼(0) -> 가까이 있던 물체가 '안 보임' 으로
    # 바뀌면 사라진 게 아니라 너무 가까워진 것으로 보고 정지 거리 안에 있다고 처리
    DEPTH_STOP_USE = True
    DEPTH_CLOSE_CM = 90         # 이보다 가까이 보이던 물체가 측정 불가로 바뀌면 '너무 가까움'
    # '너무 가까움' 은 다시 유효한 거리가 잡힐 때까지 유지 (후진해서 멀어지거나, '장애물 정지 끄기' 로 무시)
    DEPTH_STALE_SEC = 0.5       # 이보다 오래된 깊이 값은 정지 판단에 쓰지 않음
    # '깊이 주행' 모드 (depth_nav.py): 초음파·카메라·LiDAR 를 끄고 깊이 카메라만으로 장애물을 피해 주행
    DEPTH_HFOV_DEG = 87         # D455 깊이 화각 (가로·세로)
    DEPTH_VFOV_DEG = 58
    DEPTH_CAM_X_CM = 20         # LiDAR 중심에서 깊이 카메라까지 (앞이 +, 추정값)
    DEPTH_CAM_HEIGHT_CM = 15    # 카메라 높이 기본값 (실제로는 바닥에서 스스로 추정)
    DEPTH_FLOOR_MIN_M = 0.05    # 바닥 추정값이 이 범위 밖이면 무시
    DEPTH_FLOOR_MAX_M = 0.50
    DEPTH_OBST_MIN_CM = 4       # 바닥에서 이 높이 ~ 아래 높이의 점만 장애물
    DEPTH_OBST_MAX_CM = 45
    DEPTH_NAV_STRIDE = 4        # 깊이 영상을 이 간격으로 줄여서 계산 (424x240 -> 106x60)
    DEPTH_NAV_RANGE_M = 3.0     # 이보다 먼 것은 보지 않음
    DEPTH_NAV_MARGIN_CM = 6     # 통로 폭 = 차 폭 + 양쪽 이만큼
    DEPTH_DIR_MAX_DEG = 35      # 고를 수 있는 방향 범위 (화각 안)
    DEPTH_DIR_STEP_DEG = 5
    DEPTH_TURN_PENALTY = 0.5    # 정면에서 1° 벗어날 때마다 여유 거리에서 빼는 cm (정면 선호)
    DEPTH_CHANGE_PENALTY = 0.3  # 지난번 방향에서 1° 바뀔 때마다 빼는 cm (흔들림 방지)
    DEPTH_NAV_STOP_CM = 35      # 고른 방향의 여유 거리가 이보다 짧으면 정지 (모든 방향이 막힘)

    # ---------------- 먼 거리 웹캠 (far_view.py). USB 웹캠으로 1.2~4 m 앞 기준선을 미리 봄
    USE_WEBCAM = False          # 꺼 둠: 켜면 시스템이 느려짐 (다시 쓰려면 True 또는 teleop.py --webcam)
    WEBCAM_DEV = '/dev/video1'  # 0 은 CSI 카메라
    WEBCAM_W = 640              # 이 웹캠은 640x480 / 320x240 만 지원
    WEBCAM_H = 480
    # 아래 설치 값은 추정치입니다. 자로 재서 맞추세요 (README '먼 거리 웹캠').
    WEBCAM_X_CM = 20            # LiDAR 중심에서 웹캠까지 (앞이 +)
    WEBCAM_HEIGHT_CM = 15       # 바닥에서 렌즈까지
    WEBCAM_PITCH_DEG = 3        # 아래로 숙인 각도 (수평 = 0)
    WEBCAM_HFOV_DEG = 60        # 가로 화각
    LINE_WIDTH_M = 0.025        # 기준선 폭 (검출할 때 선 굵기 기대값)
    FAR_NEAR_M = 0.5            # 웹캠으로 기준선을 찾는 구간 (웹캠에서 m). 가까운 곳에서 잡아 멀리까지 따라감
    FAR_FAR_M = 4.0
    FAR_STEP_M = 0.10           # 선을 따라가는 한 걸음 (m)
    FAR_MIN_POINTS = 5          # 이만큼 이어져야 '보임' (= 0.4 m 이상)
    FAR_GATE_M = 0.12           # 추적 중: 예상 위치에서 이 거리 안의 선만 인정
    FAR_ACQUIRE_M = 0.15        # 처음 잡을 때: 정면에서 이 거리 안의 선만 인정 (옆 차선 오인 방지)
    FAR_LOOKAHEAD_M = 1.0       # 전방 주시점 (가까운 기준선을 놓쳤을 때 이 점을 향해 조향). 길면 곡선에서 덜 꺾임
    FAR_CURVE_MIN = 0.1         # 곡률(1/m)이 이보다 작으면 직선으로 보고 감속하지 않음
    FAR_CURVE_SLOW = 0.5        # 감속 = 1 - 이 값 x (|곡률| - FAR_CURVE_MIN)
    FAR_MIN_SPEED_FACTOR = 0.55 # 곡선 감속 하한
    K_FAR_FF = 0.0              # 가까운 기준선을 따라갈 때 먼 곡선 방향을 미리 더하는 비율
                                #  (시뮬레이션에서 0.5 는 곡선 앞에서 미리 꺾어 오차가 2배 -> 기본은 끔, 감속만 사용)

    # ---------------- 주행 화면: 예상 경로·장애물 (scene.py). 좌표는 LiDAR 중심 기준 cm
    # 아래 차체·카메라 치수는 추정값입니다. 자로 재서 맞추면 화면의 경로가 실제와 겹칩니다.
    MAX_STEER_DEG = 25          # 조향 1.0 일 때 앞바퀴 각도
    WHEELBASE_CM = 20           # 앞·뒤 축 사이
    REAR_AXLE_X_CM = -6         # LiDAR 중심에서 뒤축까지 (뒤가 -)
    CAR_WIDTH_CM = 20           # 차 폭
    PATH_MARGIN_CM = 5          # 경로 폭 = 차 폭 + 양쪽 여유 (LIDAR_CORRIDOR_CM 와 비슷하게)
    PATH_LENGTH_CM = 200        # 화면에 그릴 경로 길이
    SCENE_RANGE_CM = 400        # 이보다 먼 LiDAR 점은 장면에서 뺌
    CLUSTER_GAP_CM = 12         # 이웃한 점이 이보다 가까우면 같은 물체
    BOX_MAX_CM = 60             # 이보다 큰 묶음은 벽으로 보고 상자를 그리지 않음
    SCENE_MAX_BOXES = 20
    CAM_X_CM = 20               # LiDAR 중심에서 카메라까지 (앞이 +)  — RealSense 컬러 기준 (추정값)
    CAM_HEIGHT_CM = 15          # 바닥에서 카메라 렌즈까지
    CAM_PITCH_DEG = 0           # 카메라가 아래로 숙인 각도 (RealSense 는 수평으로 달려 있음)
    CAM_HFOV_DEG = 90           # D455 컬러 가로 화각

    # ---------------- GPS (u-blox 7, USB /dev/ttyACM0, NMEA 9600bps) — gps.py
    USE_GPS = True
    GPS_PORT = 'auto'           # 'auto' 면 /dev/serial/by-id/*u-blox* -> /dev/ttyACM* 순으로 찾음
    GPS_BAUD = 9600
    GPS_STALE_SEC = 3.0         # 이보다 오래 새 위치가 없으면 '수신 끊김'
    GPS_TRACK_MIN_M = 1.0       # 지난 점에서 이만큼 움직여야 궤적에 점을 더함 (제자리 흔들림 무시)
    GPS_TRACK_MAX = 3000        # 궤적에 보관할 최대 점 수
    GPS_LOG = True              # 위치를 gps_log/날짜_시각.csv 에 기록 (나중에 경로 주행에 쓸 수 있음)
    GPS_SIM_ORIGIN = (37.5665, 126.9780)   # 시뮬레이터에서 출발점으로 쓸 위도·경도


def use_csi_camera(cfg):
    """주 카메라를 기존 CSI 카메라(300x300, 20° 숙임)로 쓸 때의 값 (v1 과 같음)"""
    cfg.CAMERA_SOURCE = 'csi'
    cfg.CAM_W, cfg.CAM_H = cfg.CSI_W, cfg.CSI_H
    cfg.ROI_TOP, cfg.ROI_BOTTOM = 130, 280
    cfg.MAX_RUN_PX = 80
    cfg.LASER_MAX_AREA = 600
    cfg.CAM_X_CM, cfg.CAM_HEIGHT_CM, cfg.CAM_PITCH_DEG, cfg.CAM_HFOV_DEG = 18, 20, 20, 62
