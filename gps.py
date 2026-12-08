# -*- coding: utf-8 -*-
"""
GPS 수신기 (u-blox 7, USB CDC -> /dev/ttyACM0) 의 NMEA 문장을 읽어 최신 위치와 궤적을 보관.

pynmea2 없이 GGA(위치·위성 수·HDOP·고도)와 RMC(위치·속도·진행 방향·날짜)만 직접 해석합니다.
읽기는 별도 스레드에서 하고, 제어 스레드·HTTP 스레드는 latest()/track() 으로 복사본만 가져갑니다.

  latest() -> dict 또는 None
     fix      : 0 없음, 1 GPS, 2 DGPS(SBAS) ...  (GGA 품질값)
     lat, lon : 도 (북위·동경 +)
     alt      : 해발 고도 m
     sats     : 계산에 쓴 위성 수
     hdop     : 수평 정밀도 저하율 (작을수록 정확, 1~2 좋음, 5 이상 나쁨)
     speed_kmh, course : 속도, 진행 방향 (북=0°, 시계 방향) — 움직일 때만 의미 있음
     utc      : 'YYYY-MM-DD HH:MM:SS' (RMC 의 UTC)
     age      : 마지막 위치를 받은 뒤 지난 초
     ok       : 위치가 유효하고 오래되지 않았으면 True
"""
import glob
import math
import os
import threading
import time

EARTH_R = 6371000.0


def nmea_checksum_ok(line):
    if not line.startswith('$') or '*' not in line:
        return False
    body, _, cs = line[1:].partition('*')
    x = 0
    for ch in body:
        x ^= ord(ch)
    try:
        return x == int(cs[:2], 16)
    except ValueError:
        return False


def _deg(v, hemi):
    """NMEA ddmm.mmmm / dddmm.mmmm -> 도"""
    if not v:
        return None
    dot = v.find('.')
    if dot < 0:
        dot = len(v)
    d = float(v[:dot - 2]) + float(v[dot - 2:]) / 60.0
    return -d if hemi in ('S', 'W') else d


def _f(v):
    try:
        return float(v)
    except ValueError:
        return None


def distance_m(lat1, lon1, lat2, lon2):
    """두 점 사이 거리 (m, 짧은 거리용 등거리 근사)"""
    x = math.radians(lon2 - lon1) * math.cos(math.radians((lat1 + lat2) / 2.0))
    y = math.radians(lat2 - lat1)
    return EARTH_R * math.hypot(x, y)


def offset_latlon(lat, lon, east_m, north_m):
    """(lat, lon) 에서 동쪽·북쪽으로 몇 m 옮긴 점"""
    dlat = math.degrees(north_m / EARTH_R)
    dlon = math.degrees(east_m / (EARTH_R * math.cos(math.radians(lat))))
    return lat + dlat, lon + dlon


class NmeaState(object):
    """NMEA 문장을 한 줄씩 넣으면 최신 값을 모아 둠 (스레드와 무관, 시험하기 쉽게 분리)."""

    def __init__(self):
        self.fix = 0
        self.lat = self.lon = self.alt = None
        self.sats = None
        self.hdop = None
        self.speed_kmh = None
        self.course = None
        self.utc = None
        self.t_pos = None           # 마지막 유효 위치를 받은 시각 (time.time)
        self.sats_view = None

    def feed(self, line, now=None):
        """한 줄 해석. 위치가 새로 들어왔으면 True"""
        now = time.time() if now is None else now
        line = line.strip()
        if not nmea_checksum_ok(line):
            return False
        f = line[1:line.index('*')].split(',')
        kind = f[0][2:]             # GP / GN / GL ... 앞 두 글자는 위성계
        try:
            if kind == 'GGA' and len(f) >= 10:
                self.fix = int(f[6] or 0)
                self.sats = int(f[7] or 0)
                self.hdop = _f(f[8])
                self.alt = _f(f[9])
                if self.fix > 0:
                    lat, lon = _deg(f[2], f[3]), _deg(f[4], f[5])
                    if lat is not None and lon is not None:
                        self.lat, self.lon, self.t_pos = lat, lon, now
                        return True
            elif kind == 'RMC' and len(f) >= 10:
                if f[2] == 'A':
                    kn = _f(f[7])
                    self.speed_kmh = None if kn is None else kn * 1.852
                    self.course = _f(f[8])
                    if f[1] and f[9] and len(f[9]) == 6:
                        d, t = f[9], f[1]
                        self.utc = '20%s-%s-%s %s:%s:%s' % (d[4:6], d[2:4], d[0:2], t[0:2], t[2:4], t[4:6])
                else:
                    self.speed_kmh = self.course = None
            elif kind == 'GSV' and len(f) >= 4:
                self.sats_view = int(f[3] or 0)
        except (ValueError, IndexError):
            pass
        return False

    def snapshot(self, now, stale_sec):
        age = None if self.t_pos is None else now - self.t_pos
        return {'fix': self.fix, 'lat': self.lat, 'lon': self.lon, 'alt': self.alt,
                'sats': self.sats, 'sats_view': self.sats_view, 'hdop': self.hdop,
                'speed_kmh': self.speed_kmh, 'course': self.course, 'utc': self.utc,
                'age': age, 'ok': self.fix > 0 and age is not None and age < stale_sec}


def find_gps_port():
    for pat in ('/dev/serial/by-id/*u-blox*', '/dev/serial/by-id/*GPS*', '/dev/serial/by-id/*GNSS*',
                '/dev/ttyACM*'):
        found = sorted(glob.glob(pat))
        if found:
            return found[0]
    return None


class Track(object):
    """움직인 점만 모은 궤적 + CSV 기록"""

    def __init__(self, cfg, log_dir=None):
        self.cfg = cfg
        self.points = []            # [(lat, lon, t)]
        self._log = None
        self._log_dir = log_dir

    def add(self, lat, lon, now, snap=None):
        c = self.cfg
        if self.points and distance_m(self.points[-1][0], self.points[-1][1], lat, lon) < c.GPS_TRACK_MIN_M:
            return
        self.points.append((lat, lon, now))
        if len(self.points) > c.GPS_TRACK_MAX:
            del self.points[:len(self.points) - c.GPS_TRACK_MAX]
        if self._log_dir and getattr(c, 'GPS_LOG', False):
            try:
                if self._log is None:
                    if not os.path.isdir(self._log_dir):
                        os.makedirs(self._log_dir)
                    name = time.strftime('%Y%m%d_%H%M%S.csv', time.localtime(now))
                    self._log = open(os.path.join(self._log_dir, name), 'a')
                    self._log.write('time,lat,lon,alt,fix,sats,hdop,speed_kmh,course\n')
                s = snap or {}
                self._log.write('%.2f,%.7f,%.7f,%s,%s,%s,%s,%s,%s\n' % (
                    now, lat, lon, s.get('alt'), s.get('fix'), s.get('sats'), s.get('hdop'),
                    s.get('speed_kmh'), s.get('course')))
                self._log.flush()
            except (IOError, OSError) as e:
                print('[gps] 기록 실패: %s' % e)
                self._log_dir = None

    def clear(self):
        self.points = []

    def close(self):
        if self._log is not None:
            self._log.close()
            self._log = None


class GPS(object):
    def __init__(self, cfg):
        self.cfg = cfg
        self.port = None
        self._state = NmeaState()
        self._track = Track(cfg, os.path.join(os.path.dirname(os.path.abspath(__file__)), 'gps_log'))
        self._lock = threading.Lock()
        self._on = True
        self._running = True
        self.error = None
        self._t = threading.Thread(target=self._loop)
        self._t.daemon = True
        self._t.start()

    def _open(self):
        import serial                       # pyserial (Jetson 에 설치되어 있음)
        port = self.cfg.GPS_PORT if self.cfg.GPS_PORT != 'auto' else find_gps_port()
        if port is None:
            self.error = 'GPS 수신기를 찾을 수 없음'
            return None
        try:
            s = serial.Serial(port, self.cfg.GPS_BAUD, timeout=1.0)
        except Exception as e:
            self.error = '%s 열기 실패: %s' % (port, e)
            return None
        if self.port != port:
            print('[gps] %s 에서 수신' % port)
        self.port, self.error = port, None
        return s

    def _loop(self):
        ser = None
        while self._running:
            if not self._on:
                if ser is not None:
                    ser.close()
                    ser = None
                time.sleep(0.3)
                continue
            if ser is None:
                ser = self._open()
                if ser is None:
                    time.sleep(3.0)
                    continue
            try:
                raw = ser.readline()
            except Exception as e:          # 케이블이 빠짐 등
                self.error = '읽기 오류: %s' % e
                try:
                    ser.close()
                except Exception:
                    pass
                ser = None
                time.sleep(1.0)
                continue
            if not raw:
                continue
            line = raw.decode('ascii', 'replace')
            now = time.time()
            with self._lock:
                if self._state.feed(line, now):
                    st = self._state
                    self._track.add(st.lat, st.lon, now, st.snapshot(now, self.cfg.GPS_STALE_SEC))
        if ser is not None:
            ser.close()

    def enable(self, on):
        self._on = bool(on)

    def latest(self):
        now = time.time()
        with self._lock:
            d = self._state.snapshot(now, self.cfg.GPS_STALE_SEC)
        d['port'] = self.port
        d['error'] = self.error
        d['on'] = self._on
        return d

    def track(self):
        with self._lock:
            return [(round(a, 7), round(b, 7)) for a, b, _ in self._track.points]

    def clear_track(self):
        with self._lock:
            self._track.clear()

    def close(self):
        self._running = False
        self._track.close()


class SimGPS(object):
    """시뮬레이터용: 차의 평면 위치(m)를 GPS_SIM_ORIGIN 기준 위도·경도로 바꿔 돌려줌"""

    def __init__(self, cfg, pose_fn):
        self.cfg = cfg
        self.pose_fn = pose_fn            # () -> (동쪽 m, 북쪽 m, 속도 m/s, 진행 방향 °)
        self._on = True
        self._track = Track(cfg)
        self.port = 'sim'

    def enable(self, on):
        self._on = bool(on)

    def latest(self):
        if not self._on:
            return {'on': False, 'ok': False, 'fix': 0, 'port': self.port, 'error': None}
        x, y, v, course = self.pose_fn()
        lat, lon = offset_latlon(self.cfg.GPS_SIM_ORIGIN[0], self.cfg.GPS_SIM_ORIGIN[1], x, y)
        now = time.time()
        self._track.add(lat, lon, now)
        return {'fix': 1, 'lat': lat, 'lon': lon, 'alt': 30.0, 'sats': 9, 'sats_view': 12, 'hdop': 0.9,
                'speed_kmh': v * 3.6, 'course': course, 'utc': time.strftime('%Y-%m-%d %H:%M:%S', time.gmtime(now)),
                'age': 0.0, 'ok': True, 'port': self.port, 'error': None, 'on': True}

    def track(self):
        return [(round(a, 7), round(b, 7)) for a, b, _ in self._track.points]

    def clear_track(self):
        self._track.clear()

    def close(self):
        pass
