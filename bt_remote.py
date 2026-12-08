# -*- coding: utf-8 -*-
"""
블루투스로 AutoCar III 원격 조종 (PC 에서 실행).

LAN 케이블 없이 블루투스(RFCOMM)로 AutoCar 에 연결하고, 같은 조종 화면을
이 PC 의 브라우저(http://127.0.0.1:8080)에 띄웁니다.

준비
  1. AutoCar 와 PC 를 블루투스로 페어링합니다 (README 참고).
  2. AutoCar 에서     : python3 teleop.py --bluetooth
  3. PC 에서          : python bt_remote.py 40:1C:83:42:B4:FD    (AutoCar 의 BT 주소)
  4. PC 브라우저      : http://127.0.0.1:8080

AutoCar 의 BT 주소는 AutoCar 터미널에서 `hciconfig` 의 'BD Address' 로 확인합니다.
블루투스는 대역폭이 작아 영상은 저화질로, 초당 10장 정도로 보입니다.

안전 장치
  - 브라우저 명령이 0.5초 끊기면 PC 가 속도 0 을 보냅니다.
  - 블루투스 연결이 끊기면 AutoCar 쪽 데드맨이 0.5초 안에 차를 세우고, PC 는 자동 재연결합니다.

표준 라이브러리만 사용합니다 (Windows 는 Python 3.9 이상, Linux 는 3.6 이상).
"""
import argparse
import json
import socket
import sys
import threading
import time

from teleop_web import Server, make_handler

BT_CHANNEL = 22         # teleop.py 의 BT_CHANNEL 과 같아야 함
REQUEST_HZ = 10
DEADMAN_SEC = 0.5       # 브라우저 명령이 이만큼 끊기면 속도 0 전송
IO_TIMEOUT = 3.0


def bt_connect(addr, channel):
    if not hasattr(socket, 'AF_BLUETOOTH'):
        raise OSError('이 Python 은 블루투스 소켓을 지원하지 않습니다 (Windows 는 Python 3.9 이상)')
    s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
    s.settimeout(15.0)
    s.connect((addr, channel))
    return s


def tcp_connect(host, port):
    return socket.create_connection((host, port), timeout=5.0)


class BtLink(object):
    """teleop_web 화면이 쓰는 command/status/jpeg 를 블루투스 너머의 AutoCar 로 이어 줍니다."""

    def __init__(self, connect, label):
        self._connect = connect
        self._label = label
        self._lock = threading.Lock()
        self._cmd = (0.0, 0.0, False, 'manual', False)
        self._last_cmd = 0.0
        self._status = {}
        self._up = False
        self._error = '연결 중'
        self._max_speed = 60
        self._jpeg = None
        self._jpeg_id = 0
        self._have = -1
        self._rtt = None

    # ---------------------------------------------------------------- 웹 화면에서 호출
    def command(self, speed, steer, override, mode='manual', overlay=False, client=None, stop=False):
        with self._lock:
            self._cmd = (0.0 if stop else speed, steer, override, mode, overlay)
            self._last_cmd = time.time()
        return True

    def status(self):
        with self._lock:
            if self._up:
                return dict(self._status)
            return {'speed': 0, 'steer': 0.0, 'connected': False, 'front': None, 'rear': None,
                    'lidar': None, 'battery': None, 'override': False, 'link_down': True,
                    'blocked': '블루투스 %s' % self._error, 'max_speed': self._max_speed}

    def jpeg(self):
        with self._lock:
            return self._jpeg_id, self._jpeg

    # ---------------------------------------------------------------- 통신 스레드
    def start(self):
        t = threading.Thread(target=self._run)
        t.daemon = True
        t.start()

    def _run(self):
        while True:
            try:
                print('[bt] %s 에 연결 중…' % self._label)
                sock = self._connect()
            except OSError as e:
                self._down('연결 실패 — 재시도 중')
                print('[bt] 연결 실패: %s' % e)
                time.sleep(2.0)
                continue
            print('[bt] 연결됨')
            try:
                self._session(sock)
            except (OSError, ValueError) as e:
                print('[bt] 연결 끊김: %s' % e)
            finally:
                sock.close()
            self._down('연결 끊김 — 재연결 중')
            time.sleep(1.0)

    def _down(self, why):
        with self._lock:
            self._up = False
            self._error = why

    def _session(self, sock):
        sock.settimeout(IO_TIMEOUT)
        rfile = sock.makefile('rb')
        period = 1.0 / REQUEST_HZ
        try:
            while True:
                t0 = time.time()
                with self._lock:
                    speed, steer, override, mode, overlay = self._cmd
                    if t0 - self._last_cmd > DEADMAN_SEC:
                        speed = 0.0
                    have = self._have
                req = {'speed': speed, 'steer': steer, 'override': override, 'have': have,
                       'mode': mode, 'overlay': overlay}
                sock.sendall(json.dumps(req).encode('utf-8') + b'\n')

                line = rfile.readline(4096)
                if not line:
                    raise OSError('AutoCar 가 연결을 닫았습니다')
                if not line.startswith(b'{'):
                    raise OSError('teleop.py 가 아닌 다른 서비스가 응답했습니다 (%r). '
                                  'AutoCar 에서 teleop.py --bluetooth 가 실행 중인지, '
                                  '--channel 번호가 같은지 확인하세요' % line[:20])
                st = json.loads(line.decode('utf-8'))
                n = int(st.pop('jpeg', 0))
                fid = st.pop('frame', None)
                jpg = rfile.read(n) if n else b''
                if len(jpg) != n:
                    raise OSError('영상 수신이 끊겼습니다')
                rtt = time.time() - t0
                with self._lock:
                    self._up = True
                    self._status = st
                    self._max_speed = st.get('max_speed', self._max_speed)
                    self._rtt = rtt if self._rtt is None else 0.8 * self._rtt + 0.2 * rtt
                    st['rtt_ms'] = int(self._rtt * 1000)
                    if n:
                        self._jpeg = jpg
                        self._jpeg_id += 1
                        self._have = fid
                time.sleep(max(0.0, period - (time.time() - t0)))
        finally:
            rfile.close()


def main():
    p = argparse.ArgumentParser(description='블루투스로 AutoCar III 원격 조종 (PC 에서 실행)')
    p.add_argument('address', nargs='?', help='AutoCar 블루투스 주소 (예: 40:1C:83:42:B4:FD)')
    p.add_argument('--channel', type=int, default=BT_CHANNEL, help='RFCOMM 채널 (기본 %d)' % BT_CHANNEL)
    p.add_argument('--port', type=int, default=8080, help='이 PC 에서 열 웹 화면 포트')
    p.add_argument('--tcp', metavar='HOST:PORT', help='블루투스 대신 TCP 로 연결 (teleop.py --bt-tcp 시험용)')
    args = p.parse_args()

    if args.tcp:
        host, port = args.tcp.rsplit(':', 1)
        link = BtLink(lambda: tcp_connect(host, int(port)), 'TCP %s' % args.tcp)
    elif args.address:
        link = BtLink(lambda: bt_connect(args.address, args.channel),
                      '%s 채널 %d' % (args.address, args.channel))
    else:
        p.error('AutoCar 블루투스 주소를 적어 주세요 (AutoCar 에서 hciconfig 로 확인)')

    link.start()
    server = Server(('127.0.0.1', args.port), make_handler(link))
    print('[bt] 브라우저에서 http://127.0.0.1:%d 에 접속하세요 (Ctrl+C 로 종료)' % args.port)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    print('[bt] 종료합니다.')


if __name__ == '__main__':
    main()
    sys.stdout.flush()
