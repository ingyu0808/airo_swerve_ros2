"""MDROBOT MDT(MD400T) RS485 프로토콜 (C++ md_protocol.hpp와 같은 내용의 파이썬판).

기준: 실물 MD400T를 돌려 본 시험 프로그램(MD400T·RMD 실물 시험 프로그램).
  19200 bps 8N1, 보내는 머리 183 184 / 받는 머리 184 183, PID 207(D6 = 0)을 보낸 뒤 PID 4로 210을 요청,
  패킷 사이 전송 시간 + 4 ms. 쓰기에는 PID 7(ACK)이 올 수 있다.
패킷: RMID | TMID | ID | PID | LEN | DATA | CHK,  CHK = (−합) & 0xFF
"""
import os
import select
import struct
import termios
import time
import tty

MID_DRIVER = 183
MID_PC_MMI = 184      # 시험 프로그램이 쓰는 PC 쪽 MID (기본)
MID_PC = 172          # 공식 ROS1 노드 값 (실물 미확인)

PID_REQ_PID_DATA = 4
PID_ACK = 7
PID_COMMAND = 10
PID_POSI_RESET = 13
PID_COM_WATCH_DELAY = 185
PID_MODEL = 205
PID_PNT_VEL_CMD = 207
PID_PNT_MAIN_DATA = 210
PID_BAUD = 135            # 통신 속도: 1=9600 2=19200 3=38400 4=57600 5=115200 (MDROBOT 안내, 전원 껐다 켜면 적용)
BAUD_CODES = {9600: 1, 19200: 2, 38400: 3, 57600: 4, 115200: 5}
PID_USE_ENC_POSI = 46     # 1이면 PID 210 위치가 엔코더 카운트 (0이면 홀 센서, MDROBOT 안내)

CMD_ALARM_RESET = 8
CMD_POSI_RESET = 10

DEFAULT_BAUD = 19200
STATE_BITS = ['알람', '속도 제어 실패', '과전압/저전압', '과온도', '과부하/FAULT', '홀센서/엔코더 감지 실패',
              '회전방향 불일치', '스톨']

# 시작 점검 (시험 프로그램 controller.py의 EXPECTED, PID 71, PID 185와 같은 기준): (PID, 바이트 수, 최소, 최대, 뜻)
STARTUP_PARAMS = [
    (79, 1, 5, 5, '시험 프로그램 기준값'),
    (21, 1, 15, 15, 'MOT1 홀 타입 = 극수/2 (MDH250 30극)'),
    (65, 1, 15, 15, 'MOT2 홀 타입 = 극수/2 (MDH250 30극)'),
    (156, 2, 4096, 4096, 'MOT1 엔코더 PPR (MDH250 4096)'),
    (170, 2, 4096, 4096, 'MOT2 엔코더 PPR (MDH250 4096)'),
    (PID_USE_ENC_POSI, 1, 1, 1, '위치를 엔코더로 셈. 0이면 홀 센서(한 바퀴 90)라 odom이 1/180 → ros2 run airo_swerve_base md_setup encoder'),
    (82, 1, 0, 0, '시험 프로그램 기준값'),
    (71, 1, 0, 1, '시험 프로그램 기준값 (0 또는 1)'),
    (PID_COM_WATCH_DELAY, 2, 3, 10, '통신 감시 0.3~1.0 s (끊기면 드라이버가 스스로 정지)'),
]


def checksum(data):
    return (-sum(data)) & 0xFF


def build_packet(rmid, tmid, dev_id, pid, data=b''):
    body = bytes([rmid, tmid, dev_id, pid, len(data)]) + bytes(data)
    return body + bytes([checksum(body)])


def pnt_velocity_command(dev_id, rpm1, rpm2, reply=False, pc_mid=MID_PC_MMI):
    data = struct.pack('<BhBhB', 1, int(rpm1), 1, int(rpm2), 2 if reply else 0)
    return build_packet(MID_DRIVER, pc_mid, dev_id, PID_PNT_VEL_CMD, data)


def request_pid(dev_id, pid, pc_mid=MID_PC_MMI):
    return build_packet(MID_DRIVER, pc_mid, dev_id, PID_REQ_PID_DATA, bytes([pid]))


def command(dev_id, cmd, pc_mid=MID_PC_MMI):
    return build_packet(MID_DRIVER, pc_mid, dev_id, PID_COMMAND, bytes([cmd]))


def set_comm_watch(dev_id, ticks, pc_mid=MID_PC_MMI):
    return build_packet(MID_DRIVER, pc_mid, dev_id, PID_COM_WATCH_DELAY, struct.pack('<H', ticks))


def is_md400t(raw):
    name = bytes(raw).rstrip(b'\0 ').decode('ascii', errors='replace')
    return name == 'MD400T' or name.startswith('MD400T-'), name


def check_startup_params(dev_id, values):
    """values: {PID: 값} → 문제 목록 (정상이면 빈 목록)"""
    problems = []
    for pid, _, lo, hi, meaning in STARTUP_PARAMS:
        if pid not in values:
            problems.append(f'PID {pid} 읽기 실패')
        elif not lo <= values[pid] <= hi:
            expect = lo if lo == hi else f'{lo}~{hi}'
            problems.append(f'PID {pid} = {values[pid]} (기대 {expect}, {meaning})')
    return [f'MD400T#{dev_id} 설정: {p}' for p in problems]


def main_data_payload(channels):
    """channels: [(rpm, current, state, position), (…)] → PID 210 데이터 18바이트"""
    return b''.join(struct.pack('<hhBi', int(r), int(c), int(s), int(p)) for r, c, s, p in channels)


def parse_main_data(data):
    if len(data) < 18:
        return None
    out = []
    for c in range(2):
        rpm, cur, state, pos = struct.unpack_from('<hhBi', data, 9 * c)
        out.append({'rpm': rpm, 'current': cur, 'state': state, 'position': pos})
    return out


def state_string(state):
    if state == 0:
        return '정상'
    return ', '.join(name for b, name in enumerate(STATE_BITS) if state & (1 << b))


class Packet:
    __slots__ = ('rmid', 'tmid', 'id', 'pid', 'data')

    def __init__(self, rmid, tmid, dev_id, pid, data):
        self.rmid, self.tmid, self.id, self.pid, self.data = rmid, tmid, dev_id, pid, bytes(data)

    def __repr__(self):
        return f'Packet(rmid={self.rmid}, tmid={self.tmid}, id={self.id}, pid={self.pid}, data={self.data.hex()})'


class Parser:
    """바이트 스트림 → 체크섬이 맞는 패킷. 헤더가 이상하면 한 바이트씩 버린다."""

    MIDS = (MID_PC, MID_DRIVER, MID_PC_MMI)

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data):
        self.buf.extend(data)
        if len(self.buf) > 4096:
            del self.buf[:-1024]

    def packets(self):
        while len(self.buf) >= 6:
            b = self.buf
            if b[0] not in self.MIDS or b[1] not in self.MIDS or b[4] > 64:
                del b[0]
                continue
            total = 5 + b[4] + 1
            if len(b) < total:
                return
            if sum(b[:total]) & 0xFF == 0:
                pkt = Packet(b[0], b[1], b[2], b[3], b[5:5 + b[4]])
                del b[:total]
                yield pkt
            else:
                del b[0]


_BAUDS = {9600: termios.B9600, 19200: termios.B19200, 38400: termios.B38400, 57600: termios.B57600,
          115200: termios.B115200, 230400: termios.B230400}


def _set_low_latency(fd):
    """FTDI(U2D2 등) 기본 16 ms 모아 보내기를 끈다 (ASYNC_LOW_LATENCY). pty 등은 무시"""
    import array
    import fcntl
    tiocgserial, tiocsserial, async_low_latency = 0x541E, 0x541F, 1 << 13
    buf = array.array('i', [0] * 32)
    try:
        fcntl.ioctl(fd, tiocgserial, buf, True)
        buf[4] |= async_low_latency  # serial_struct.flags
        fcntl.ioctl(fd, tiocsserial, buf)
        return True
    except OSError:
        return False


class SerialPort:
    """표준 라이브러리(termios)만 쓰는 8N1 원시 시리얼 포트 (pyserial 의존 없음)."""

    def __init__(self, path, baud):
        if baud not in _BAUDS:
            raise ValueError(f'지원하지 않는 속도 {baud}')
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        tty.setraw(self.fd)
        attr = termios.tcgetattr(self.fd)
        attr[2] = (attr[2] & ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | termios.CRTSCTS)) \
            | termios.CS8 | termios.CREAD | termios.CLOCAL
        attr[4] = attr[5] = _BAUDS[baud]
        termios.tcsetattr(self.fd, termios.TCSANOW, attr)
        _set_low_latency(self.fd)
        termios.tcflush(self.fd, termios.TCIOFLUSH)

    def close(self):
        os.close(self.fd)

    def write(self, data):
        view = memoryview(bytes(data))
        while view:
            select.select([], [self.fd], [], 0.1)
            try:
                n = os.write(self.fd, view)
            except BlockingIOError:
                continue
            view = view[n:]
        termios.tcdrain(self.fd)

    def read(self, timeout):
        r, _, _ = select.select([self.fd], [], [], max(0.0, timeout))
        if not r:
            return b''
        try:
            return os.read(self.fd, 1024)
        except BlockingIOError:
            return b''

    def flush_input(self):
        termios.tcflush(self.fd, termios.TCIFLUSH)


class Bus:
    """MD 드라이버와 요청-응답 (설정 도구용). 시험 프로그램 bus.py와 같은 간격으로 보낸다."""

    def __init__(self, path, baud=DEFAULT_BAUD, pc_mid=MID_PC_MMI):
        self.port = SerialPort(path, baud)
        self.baud = baud
        self.parser = Parser()
        self.pc_mid = pc_mid

    def close(self):
        self.port.close()

    def send(self, packet):
        """응답 없는 패킷: 보내고 전송 시간 + 4 ms 쉰다"""
        self.port.write(packet)
        time.sleep(10 * len(packet) / self.baud + 0.004)

    def wait(self, dev_id, pid, timeout=0.15):
        end = time.monotonic() + timeout
        while True:
            left = end - time.monotonic()
            if left <= 0:
                return None
            data = self.port.read(left)
            if data:
                self.parser.feed(data)
                for p in self.parser.packets():
                    if p.tmid == MID_DRIVER and p.id == dev_id and p.pid == pid:
                        return p

    def query(self, dev_id, pid, timeout=0.15):
        """PID 4로 읽기 요청 → 응답 데이터(bytes) 또는 None"""
        self.port.flush_input()
        self.parser = Parser()
        self.port.write(request_pid(dev_id, pid, self.pc_mid))
        p = self.wait(dev_id, pid, timeout)
        time.sleep(0.002)
        return None if p is None else p.data

    def main_data(self, dev_id, timeout=0.15):
        data = self.query(dev_id, PID_PNT_MAIN_DATA, timeout)
        return None if data is None else parse_main_data(data)

    def inspect(self, dev_id):
        """모델명과 시작 점검 설정을 읽는다 → (모델명 또는 None, {PID: 값}, 문제 목록)"""
        raw = self.query(dev_id, PID_MODEL)
        if raw is None:
            return None, {}, [f'MD400T#{dev_id} 응답 없음']
        ok, name = is_md400t(raw)
        values = {}
        for pid, size, *_ in STARTUP_PARAMS:
            data = self.query(dev_id, pid)
            if data is not None and len(data) == size:
                values[pid] = int.from_bytes(data, 'little')
        problems = check_startup_params(dev_id, values)
        if not ok:
            problems.insert(0, f'MD400T#{dev_id} 모델 확인 실패 ({name!r})')
        return name, values, problems
