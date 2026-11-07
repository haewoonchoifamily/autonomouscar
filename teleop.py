# -*- coding: utf-8 -*-
"""
AutoCar III 원격 조종 (PC 브라우저에서 직접 운전).

AutoCar 에서 이 프로그램을 실행하면 작은 웹 서버가 열립니다.
PC 브라우저로 http://<AutoCar IP>:8080 에 접속하면 카메라 영상을 보면서
키보드(방향키/WASD) 나 화면 버튼으로 운전할 수 있습니다.

안전 장치
  - 데드맨: 브라우저 명령이 DEADMAN_SEC 동안 끊기면 (창 전환·네트워크 끊김) 자동 정지
  - 전방 초음파(+LiDAR)가 STOP_DIST 이내면 전진 차단, 후방이 REAR_MIN_DIST 이내면 후진 차단
    (화면의 '장애물 정지 끄기' 로 해제 가능)
  - 배터리가 BATTERY_LOW_V 이하이면 정지

실행 예
  AutoCar 에서     : python3 teleop.py            (브라우저: http://192.168.101.101:8080)
  LiDAR 켜고 시작   : python3 teleop.py --lidar     (카메라·초음파·LiDAR 는 화면 스위치로도 켜고 끔)
  블루투스도 받기   : python3 teleop.py --bluetooth (PC 에서 python bt_remote.py <AutoCar BT 주소>)
  PC 시뮬레이션    : python teleop.py --sim       (브라우저: http://127.0.0.1:8080)
                     ('localhost' 는 Windows 에서 IPv6 를 먼저 시도해 요청마다 2초씩 늦어짐)

표준 라이브러리만 사용하므로 추가 설치가 필요 없습니다 (Jetson Python 3.6 호환).
"""
import argparse
import json
import os
import socket
import subprocess
import sys
import threading
import time

import cv2

from config import Config
from controller import clip
from obstacle import LidarMonitor
from teleop_web import Server, make_handler

DEADMAN_SEC = 0.5           # 이 시간 동안 명령이 없으면 정지
CONTROL_HZ = 20
JPEG_QUALITY = 70
BT_JPEG_QUALITY = 45        # 블루투스는 대역폭이 작아 화질을 낮춤
BT_CHANNEL = 22             # RFCOMM 채널 (bt_remote.py 와 같아야 함, 낮은 번호는 헤드셋 등 시스템 서비스가 씀)


class Teleop(object):
    """하드웨어는 이 클래스의 제어 스레드에서만 다룹니다 (HTTP 스레드는 명령만 전달)."""

    SENSORS = ('camera', 'ultrasonic', 'lidar')

    def __init__(self, hw, cfg, max_speed, lidar_on=False):
        self.hw = hw
        self.cfg = cfg
        self.max_speed = max_speed
        self.lidar = None
        if hw.has_lidar():          # 연결돼 있으면 모니터는 늘 만들어 두고, 켜고 끄기만 함
            self.lidar = LidarMonitor(hw, cfg, enabled=lidar_on)
            self.lidar.start()
        # 화면의 스위치로 켜고 끄는 센서
        self._sensors = {'camera': True, 'ultrasonic': True, 'lidar': self.lidar is not None and lidar_on}
        self._cam_fps = None
        self._t_frame = None
        self._cam_size = None

        self._lock = threading.Lock()
        self._speed = 0             # 요청 속도 -max~max (음수=후진)
        self._steer = 0.0           # 요청 조향 -1(좌)~1(우)
        self._override = False      # True 면 장애물 정지 해제
        self._last_cmd = 0.0
        self._jpeg = None
        self._jpeg_id = 0
        self._frame = None
        self._small = (-1, None)    # 블루투스용 저화질 JPEG 캐시 (frame_id, bytes)
        self._status = {}
        self._running = True
        self._battery = None
        self._t_aux = 0.0
        self._thread = threading.Thread(target=self._loop)
        self._thread.daemon = True

    # ---------------------------------------------------------------- HTTP 스레드에서 호출
    def command(self, speed, steer, override):
        with self._lock:
            self._speed = int(clip(speed, -self.max_speed, self.max_speed))
            self._steer = clip(steer, -1.0, 1.0)
            self._override = override
            self._last_cmd = time.time()

    def jpeg(self):
        with self._lock:
            return self._jpeg_id, self._jpeg

    def small_jpeg(self):
        """블루투스로 보낼 저화질 JPEG (같은 프레임은 한 번만 인코딩)."""
        with self._lock:
            fid, frame, cached = self._jpeg_id, self._frame, self._small
        if frame is None:
            return fid, None
        if cached[0] != fid:
            ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, BT_JPEG_QUALITY])
            cached = (fid, buf.tobytes() if ok else None)
            with self._lock:
                self._small = cached
        return cached

    def status(self):
        with self._lock:
            return dict(self._status)

    def set_sensors(self, changes):
        """{'camera': bool, 'ultrasonic': bool, 'lidar': bool} 중 바꿀 것만."""
        with self._lock:
            for name, on in changes.items():
                if name not in self.SENSORS:
                    continue
                if name == 'lidar':
                    if self.lidar is None:
                        on = False              # 연결 안 된 LiDAR 는 켤 수 없음
                    else:
                        self.lidar.set_enabled(on)
                if name == 'camera' and not on:
                    self._jpeg, self._frame = None, None
                    self._cam_fps = self._t_frame = None
                self._sensors[name] = bool(on)
                print('[teleop] %s %s' % (name, '켬' if on else '끔'))
            if self._status:            # 다음 제어 주기 전에도 응답에 바뀐 값이 보이도록
                s = self._sensors
                self._status['sensors'] = dict(s)
                self._status['guard'] = {'front': s['ultrasonic'] or s['lidar'], 'rear': s['ultrasonic']}

    def lidar_view(self):
        """LiDAR 화면용: 점 [(각도°, cm)], 섹터 거리, 초당 스캔 수"""
        if self.lidar is None or not self.lidar.enabled:
            return {'on': False, 'available': self.lidar is not None, 'points': []}
        points, hz = self.lidar.view()
        s = self.lidar.snapshot()
        r = lambda v: None if v is None else int(round(v))
        return {'on': True, 'available': True, 'points': points,
                'hz': None if hz is None else round(hz, 1),
                'front': r(s.front) if s else None, 'left': r(s.left) if s else None,
                'right': r(s.right) if s else None, 'offset_cm': self.cfg.LIDAR_OFFSET_CM}

    # ---------------------------------------------------------------- 제어 스레드
    def start(self):
        self._thread.start()

    def stop(self):
        self._running = False
        self._thread.join(timeout=2.0)
        if self.lidar is not None:
            self.lidar.stop()
        self.hw.close()

    def _loop(self):
        period = 1.0 / CONTROL_HZ
        while self._running:
            t0 = time.time()
            try:
                self._step(t0)
            except Exception as e:
                print('[teleop] 제어 오류: %s' % e)
                self.hw.stop()
            time.sleep(max(0.0, period - (time.time() - t0)))
        self.hw.stop()

    def _step(self, now):
        cfg = self.cfg
        with self._lock:
            speed, steer, override = self._speed, self._steer, self._override
            alive = now - self._last_cmd < DEADMAN_SEC
            on = dict(self._sensors)

        frame = self.hw.frame() if on['camera'] else None
        us_front, us_rear = self.hw.ultrasonic() if on['ultrasonic'] else (None, None)
        sectors = self.lidar.snapshot() if (self.lidar is not None and on['lidar']) else None
        front, rear = us_front, us_rear
        if sectors is not None and sectors.front is not None:
            front = sectors.front if front is None else min(front, sectors.front)
        if frame is not None:
            if self._t_frame is not None:
                fps = 1.0 / max(1e-3, now - self._t_frame)
                self._cam_fps = fps if self._cam_fps is None else 0.9 * self._cam_fps + 0.1 * fps
            self._t_frame = now
            self._cam_size = '%dx%d' % (frame.shape[1], frame.shape[0])

        if now - self._t_aux > cfg.AUX_SENSOR_PERIOD:
            self._t_aux = now
            self._battery = self.hw.battery()

        blocked = ''
        if not alive:
            speed = 0
        if self._battery is not None and self._battery < cfg.BATTERY_LOW_V:
            speed, blocked = 0, '배터리 부족'
        elif not override:
            if speed > 0 and front is not None and front < cfg.STOP_DIST:
                speed, blocked = 0, '전방 장애물'
            elif speed < 0 and rear is not None and rear < cfg.REAR_MIN_DIST:
                speed, blocked = 0, '후방 장애물'
        if 0 < abs(speed) < cfg.MIN_SPEED:      # 너무 느리면 모터가 돌지 않음
            speed = cfg.MIN_SPEED if speed > 0 else -cfg.MIN_SPEED

        self.hw.drive(speed, clip(steer + cfg.STEER_TRIM, -1.0, 1.0))

        jpg = None
        if frame is not None:
            ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
            if ok:
                jpg = buf.tobytes()
        r = lambda v: None if v is None else int(round(v))
        with self._lock:
            if jpg is not None and self._sensors['camera']:   # 그사이 꺼졌으면 버림
                self._jpeg = jpg
                self._frame = frame
                self._jpeg_id += 1
            self._status = {
                'sensors': dict(self._sensors), 'lidar_available': self.lidar is not None,
                'camera': {'fps': None if self._cam_fps is None else round(self._cam_fps, 1),
                           'size': self._cam_size} if on['camera'] else None,
                'ultra': {'front': r(us_front), 'rear': r(us_rear)} if on['ultrasonic'] else None,
                # 장애물 정지에 쓸 센서가 켜져 있는지 (전방: 초음파 또는 LiDAR, 후방: 초음파)
                'guard': {'front': on['ultrasonic'] or on['lidar'], 'rear': on['ultrasonic']},
                'limits': {'stop': cfg.STOP_DIST, 'slow': cfg.SLOW_DIST,
                           'rear': cfg.REAR_MIN_DIST, 'max': cfg.ULTRA_MAX},
                'speed': speed, 'steer': round(steer, 2), 'connected': alive,
                'front': None if front is None else round(front),
                'rear': None if rear is None else round(rear),
                'lidar': None if sectors is None else {
                    'left': sectors.left and round(sectors.left),
                    'front': sectors.front and round(sectors.front),
                    'right': sectors.right and round(sectors.right)},
                'battery': self._battery, 'blocked': blocked, 'override': override,
                'max_speed': self.max_speed,
            }


# ---------------------------------------------------------------------- 블루투스 (RFCOMM)
# 요청 (PC -> 차) : JSON 한 줄  {"speed":40, "steer":0.3, "override":false, "have":12}
#                   have = PC 가 이미 받은 영상 번호 (같으면 영상을 다시 보내지 않음)
# 응답 (차 -> PC) : JSON 한 줄  {상태..., "frame":13, "jpeg":8123}  + 이어서 jpeg 바이트
# PC 는 응답을 받은 뒤 다음 요청을 보냅니다. 연결이 끊기면 데드맨으로 차가 멈춥니다.

def bt_listen(channel):
    s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
    s.bind((socket.BDADDR_ANY, channel))
    s.listen(1)
    return s


def bt_adapter_set(prop, dbus_value):
    """BlueZ 어댑터 속성 변경 (root 불필요). 예: bt_adapter_set('Pairable', 'boolean:false')"""
    subprocess.call(['dbus-send', '--system', '--dest=org.bluez', '--print-reply', '/org/bluez/hci0',
                     'org.freedesktop.DBus.Properties.Set', 'string:org.bluez.Adapter1',
                     'string:' + prop, 'variant:' + dbus_value],
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def bt_make_connectable():
    """PC 가 언제든 다시 연결할 수 있게 하되, 새 기기의 페어링은 막습니다.
    (BlueZ 는 '검색 허용' 일 때만 연결을 받으므로 검색은 켜 두고 페어링은 끔)"""
    bt_adapter_set('Pairable', 'boolean:false')
    bt_adapter_set('DiscoverableTimeout', 'uint32:0')
    bt_adapter_set('Discoverable', 'boolean:true')


def bt_paired_addresses():
    try:
        out = subprocess.check_output(['bluetoothctl', 'paired-devices'], timeout=5)
    except (OSError, subprocess.SubprocessError):
        return set()
    return set(w.upper() for w in out.decode('utf-8', 'replace').split()
               if len(w) == 17 and w.count(':') == 5)


def bt_pair_window(seconds):
    """seconds 동안 새 PC 의 페어링 요청을 자동 수락합니다 (--bt-pair)."""
    agent = subprocess.Popen(['bluetoothctl'], stdin=subprocess.PIPE,
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def say(cmd):
        agent.stdin.write((cmd + '\n').encode('ascii'))
        agent.stdin.flush()

    try:
        say('agent NoInputNoOutput')
        time.sleep(1)
        say('default-agent')
        time.sleep(1)
        bt_adapter_set('Pairable', 'boolean:true')
        bt_adapter_set('Discoverable', 'boolean:true')
        print('[teleop] %d초 동안 페어링을 받습니다. PC 의 블루투스 설정에서 "%s" 를 추가하세요.'
              % (seconds, socket.gethostname()))
        end = time.time() + seconds
        while time.time() < end:
            time.sleep(2)
            say('yes')          # 에이전트의 "Authorize ... (yes/no)" 질문에 응답
    except (OSError, ValueError):
        pass
    finally:
        bt_adapter_set('Pairable', 'boolean:false')
        try:
            say('quit')
        except (OSError, ValueError):
            pass
        agent.kill()
        print('[teleop] 페어링 창을 닫았습니다. 페어링된 PC: %s'
              % (', '.join(sorted(bt_paired_addresses())) or '없음'))


def tcp_listen(port):
    """블루투스 없이 같은 프로토콜을 시험할 때 (--bt-tcp)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(('0.0.0.0', port))
    s.listen(1)
    return s


def serve_link(listener, teleop, name, allow=None):
    """PC 한 대씩 받아 명령을 전달하고 상태·영상을 돌려줍니다 (스레드에서 실행).
    allow 가 있으면 allow() 에 들어 있는 주소(페어링된 PC)만 받습니다."""
    while True:
        conn, addr = listener.accept()
        if allow is not None and addr[0].upper() not in allow():
            print('[teleop] %s 거부: %s (페어링되지 않은 기기)' % (name, addr[0]))
            conn.close()
            continue
        print('[teleop] %s 연결: %s' % (name, addr[0]))
        conn.settimeout(2.0)
        rfile = conn.makefile('rb')
        try:
            while True:
                line = rfile.readline(1024)
                if not line:
                    break
                req = json.loads(line.decode('utf-8'))
                teleop.command(float(req.get('speed', 0)), float(req.get('steer', 0)),
                               bool(req.get('override', False)))
                fid, jpg = teleop.small_jpeg()
                if jpg is None or fid == req.get('have'):
                    jpg = b''
                st = teleop.status()
                st['frame'] = fid
                st['jpeg'] = len(jpg)
                conn.sendall(json.dumps(st).encode('utf-8') + b'\n' + jpg)
        except (OSError, ValueError) as e:
            print('[teleop] %s 오류: %s' % (name, e))
        finally:
            rfile.close()
            conn.close()
            print('[teleop] %s 연결 끊김' % name)


def start_link(listener, teleop, name, allow=None):
    t = threading.Thread(target=serve_link, args=(listener, teleop, name, allow))
    t.daemon = True
    t.start()


def local_addresses():
    """접속 주소 안내용 [(인터페이스, IPv4)] — wlan0 이 핫스팟, eth0 이 PC 유선."""
    try:
        out = subprocess.check_output(['ip', '-4', '-o', 'addr', 'show', 'up'], timeout=3)
    except (OSError, subprocess.SubprocessError):
        return [('?', '<AutoCar IP>')]
    found = []
    for line in out.decode('utf-8', 'replace').splitlines():
        parts = line.split()
        if len(parts) > 3 and parts[1] in ('wlan0', 'eth0'):
            found.append((parts[1], parts[3].split('/')[0]))
    return found or [('?', '<AutoCar IP>')]


def main():
    p = argparse.ArgumentParser(description='AutoCar III 원격 조종 (브라우저)')
    p.add_argument('--sim', action='store_true', help='PC 시뮬레이션 (pop 라이브러리 불필요)')
    p.add_argument('--port', type=int, default=8080)
    p.add_argument('--max-speed', type=int, default=60, help='브라우저에서 낼 수 있는 최대 속도 (0~99)')
    p.add_argument('--lidar', action='store_true',
                   help='시작할 때 LiDAR 를 켬 (꺼져 있어도 화면 스위치로 켤 수 있음)')
    p.add_argument('--no-lidar-hw', action='store_true', help='LiDAR 를 아예 연결하지 않음')
    p.add_argument('--bluetooth', action='store_true',
                   help='블루투스(RFCOMM)로도 조종 받기 (PC 에서 bt_remote.py 실행)')
    p.add_argument('--bt-channel', type=int, default=BT_CHANNEL, help='RFCOMM 채널 (기본 %d)' % BT_CHANNEL)
    p.add_argument('--bt-pair', type=int, nargs='?', const=120, metavar='SEC',
                   help='시작 후 SEC초(기본 120) 동안 새 PC 의 블루투스 페어링 받기')
    p.add_argument('--bt-tcp', type=int, metavar='PORT',
                   help='블루투스 대신 TCP 로 같은 프로토콜 열기 (시험용)')
    args = p.parse_args()

    cfg = Config()
    cfg.USE_LIDAR = not args.no_lidar_hw     # 연결은 해 두고, 모터는 스위치로 켜고 끔
    if args.sim:
        from hardware import SimCar
        hw = SimCar(cfg)
    else:
        from hardware import RealCar
        hw = RealCar(cfg)

    teleop = Teleop(hw, cfg, max_speed=int(clip(args.max_speed, cfg.MIN_SPEED, 99)), lidar_on=args.lidar)
    teleop.start()
    if args.bluetooth or args.bt_pair:
        try:
            start_link(bt_listen(args.bt_channel), teleop, '블루투스', allow=bt_paired_addresses)
            bt_make_connectable()
            print('[teleop] 블루투스 대기 중: 채널 %d, 페어링된 PC 만 허용 (%s)'
                  % (args.bt_channel, ', '.join(sorted(bt_paired_addresses())) or '아직 없음 → --bt-pair'))
        except (OSError, AttributeError) as e:
            print('[teleop] 블루투스를 열 수 없습니다: %s' % e)
        if args.bt_pair:
            t = threading.Thread(target=bt_pair_window, args=(args.bt_pair,))
            t.daemon = True
            t.start()
    if args.bt_tcp:
        start_link(tcp_listen(args.bt_tcp), teleop, 'TCP')
        print('[teleop] TCP 시험 포트 %d 대기 중' % args.bt_tcp)
    server = Server(('0.0.0.0', args.port), make_handler(teleop))
    print('[teleop] 브라우저에서 접속하세요 (Ctrl+C 로 종료):')
    for name, ip in local_addresses():
        print('[teleop]   %-6s http://%s:%d' % (name, ip, args.port))
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        teleop.stop()
        print('[teleop] 정지했습니다.')


if __name__ == '__main__':
    main()
    sys.stdout.flush()
    os._exit(0)     # pop 의 카메라/CAN 스레드가 남아 프로세스가 끝나지 않으므로 강제 종료
