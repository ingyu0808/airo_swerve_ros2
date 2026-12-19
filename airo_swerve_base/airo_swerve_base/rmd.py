"""MyActuator RMD-X V4.4 CAN 프로토콜 (C++ rmd_protocol.hpp와 같은 내용의 파이썬판).

출처: MyActuator "RMD CAN BUS Motor Motion Protocol V4.4"
명령 0x140+ID, 응답 0x240+ID, DLC 8, 리틀 엔디언. 각도·속도는 출력축 기준.
"""
import ctypes
import select
import socket
import struct
import time

COMMAND_BASE = 0x140
REPLY_BASE = 0x240
MAX_ID = 32

SPEED_CONTROL = 0xA2
ABSOLUTE_POSITION = 0xA4
READ_MULTI_TURN_ANGLE = 0x92
READ_STATUS1 = 0x9A
READ_STATUS2 = 0x9C
MOTOR_SHUTDOWN = 0x80
MOTOR_STOP = 0x81
SYSTEM_RESET = 0x76
SET_ZERO_CURRENT = 0x64
COMM_WATCHDOG = 0xB3
FUNCTION_CONTROL = 0x20
READ_ACCEL = 0x42    # V3: 가감속 읽기. data[1] = 종류 (아래), 응답 data[4:8] uint32 [°/s²]
WRITE_ACCEL = 0x43   # V3: 가감속 쓰기 (RAM+ROM, 전원 꺼도 유지). 100~60000 °/s²
ACCEL_KINDS = {0: '위치 가속', 1: '위치 감속', 2: '속도 가속', 3: '속도 감속'}
FUNCTION_SET_CAN_ID = 0x05

ERROR_BITS = {
    0x0002: '실속(stall)', 0x0004: '저전압', 0x0008: '과전압', 0x0010: '상 과전류', 0x0040: '전력 초과',
    0x0080: '보정 파라미터 쓰기 오류', 0x0100: '과속', 0x0800: '기판 과열', 0x1000: '모터 과열',
    0x2000: '엔코더 보정 오류', 0x4000: '엔코더 데이터 오류',
}


def _frame(cmd, d1=0, u16_at2=None, u32_at4=None, i32_at4=None):
    data = bytearray(8)
    data[0] = cmd
    data[1] = d1 & 0xFF
    if u16_at2 is not None:
        struct.pack_into('<H', data, 2, u16_at2 & 0xFFFF)
    if u32_at4 is not None:
        struct.pack_into('<I', data, 4, u32_at4 & 0xFFFFFFFF)
    if i32_at4 is not None:
        struct.pack_into('<i', data, 4, i32_at4)
    return bytes(data)


def absolute_position(angle_centideg, max_speed_dps):
    return _frame(ABSOLUTE_POSITION, u16_at2=max_speed_dps, i32_at4=int(angle_centideg))


def read_accel(kind):
    return _frame(READ_ACCEL, d1=kind)


def write_accel(kind, dps2):
    return _frame(WRITE_ACCEL, d1=kind, u32_at4=int(dps2))


def parse_accel(data):
    return struct.unpack_from('<I', data, 4)[0]


def speed_control(speed_centidps, max_torque_percent=0):
    return _frame(SPEED_CONTROL, d1=max_torque_percent, i32_at4=int(speed_centidps))


def simple(cmd):
    return _frame(cmd)


def comm_watchdog(timeout_ms):
    return _frame(COMM_WATCHDOG, u32_at4=timeout_ms)


def set_can_id(new_id):
    return _frame(FUNCTION_CONTROL, d1=FUNCTION_SET_CAN_ID, u32_at4=new_id)


def parse_motion_reply(data):
    """R2: 온도 °C, 전류 A, 속도 °/s, 각도 ° (A1/A2/A4/A8/9C 응답)"""
    temp, iq, speed, angle = struct.unpack_from('<bhhh', data, 1)
    return {'temperature': temp, 'current_a': iq * 0.01, 'speed_dps': speed, 'angle_deg': angle}


def parse_multi_turn_angle(data):
    return struct.unpack_from('<i', data, 4)[0]


def parse_status1(data):
    motor_t, mos_t, brake, volt, err = struct.unpack_from('<bbBHH', data, 1)
    return {'motor_temperature': motor_t, 'mos_temperature': mos_t, 'brake': brake,
            'voltage': volt * 0.1, 'error': err}


def error_string(err):
    if err == 0:
        return '정상'
    names = [text for bit, text in ERROR_BITS.items() if err & bit]
    return ', '.join(names) if names else f'알 수 없는 오류 0x{err:04X}'


def parse_model(data):
    """0xB5 응답 → 모델명 조각 (V4.4: D1-2 = 01 0x 인덱스, 나머지 ASCII)"""
    raw = data[3:] if data[1:3] in (b'\x01\x01', b'\x01\x02') else data[1:]
    return raw.rstrip(b'\0 ').decode('ascii', errors='replace')


class _Bus:
    def request(self, motor_id, data, timeout=0.05, expect_cmd=None):
        """명령을 보내고 그 모터의 응답(같은 명령 바이트)을 기다린다."""
        self.send(COMMAND_BASE + motor_id, data)
        expect = data[0] if expect_cmd is None else expect_cmd
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            got = self.recv(end - time.monotonic())
            if got and got[0] == REPLY_BASE + motor_id and got[1][:1] == bytes([expect]):
                return got[1]
        return None

    def model(self, motor_id):
        first = self.request(motor_id, bytes([0xB5, 1, 1, 0, 0, 0, 0, 0]))
        if first is None:
            return None
        name = parse_model(first)
        if name.upper() == 'RMD-X' and first[1:3] == b'\x01\x01':
            second = self.request(motor_id, bytes([0xB5, 1, 2, 0, 0, 0, 0, 0]))
            if second is not None:
                name += parse_model(second)
        return name


_CAN_FMT = '=IB3x8s'


class CanBus(_Bus):
    """SocketCAN 원시 소켓 (python 표준 라이브러리만 사용)."""

    def __init__(self, ifname):
        self.sock = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.sock.bind((ifname,))
        self.sock.setblocking(False)

    def close(self):
        self.sock.close()

    def send(self, can_id, data):
        self.sock.send(struct.pack(_CAN_FMT, can_id, len(data), bytes(data).ljust(8, b'\0')))

    def recv(self, timeout):
        r, _, _ = select.select([self.sock], [], [], max(0.0, timeout))
        if not r:
            return None
        can_id, dlc, data = struct.unpack(_CAN_FMT, self.sock.recv(16))
        return can_id & 0x7FF, data[:dlc]


class _VciInitConfig(ctypes.Structure):
    _fields_ = [('AccCode', ctypes.c_uint32), ('AccMask', ctypes.c_uint32), ('Reserved', ctypes.c_uint32),
                ('Filter', ctypes.c_uint8), ('Timing0', ctypes.c_uint8), ('Timing1', ctypes.c_uint8),
                ('Mode', ctypes.c_uint8)]


class _VciCanObj(ctypes.Structure):
    _fields_ = [('ID', ctypes.c_uint32), ('TimeStamp', ctypes.c_uint32), ('TimeFlag', ctypes.c_uint8),
                ('SendType', ctypes.c_uint8), ('RemoteFlag', ctypes.c_uint8), ('ExternFlag', ctypes.c_uint8),
                ('DataLen', ctypes.c_uint8), ('Data', ctypes.c_uint8 * 8), ('Reserved', ctypes.c_uint8 * 3)]


ZLG_BIT_TIMING = {1000000: (0x00, 0x14), 500000: (0x00, 0x1C), 250000: (0x01, 0x1C), 125000: (0x03, 0x1C)}


class ZlgCanBus(_Bus):
    """ZLG USBCAN-I/II (VCI API, 리눅스 libusbcan.so). 실물 시험 프로그램의 리눅스판."""

    def __init__(self, library='libusbcan.so', device_type=3, device_index=0, channel=0, bitrate=1000000):
        if bitrate not in ZLG_BIT_TIMING:
            raise ValueError(f'CAN 속도는 {sorted(ZLG_BIT_TIMING)} 중 하나')
        try:
            self.lib = ctypes.CDLL(library)
        except OSError as e:
            raise OSError(f'ZLG 라이브러리 {library}를 열 수 없다 ({e}). ZLG USBCAN 리눅스 드라이버(libusbcan.so)를 '
                          '설치하고 --zlg-library로 경로를 준다. SocketCAN 어댑터면 --backend socketcan') from e
        u32 = ctypes.c_uint32
        for name, args in (('VCI_OpenDevice', (u32, u32, u32)), ('VCI_CloseDevice', (u32, u32)),
                           ('VCI_InitCAN', (u32, u32, u32, ctypes.POINTER(_VciInitConfig))),
                           ('VCI_StartCAN', (u32, u32, u32)), ('VCI_ResetCAN', (u32, u32, u32)),
                           ('VCI_Transmit', (u32, u32, u32, ctypes.POINTER(_VciCanObj), u32)),
                           ('VCI_Receive', (u32, u32, u32, ctypes.POINTER(_VciCanObj), u32, ctypes.c_int32))):
            fn = getattr(self.lib, name)
            fn.argtypes, fn.restype = args, u32
        self.dev = (device_type, device_index)
        self.ch = (device_type, device_index, channel)
        self.pending = []
        self.buf = (_VciCanObj * 64)()
        if self.lib.VCI_OpenDevice(device_type, device_index, 0) != 1:
            raise OSError('VCI_OpenDevice 실패 (USB 연결, udev 권한 04cc:1240, 다른 프로그램 점유 확인)')
        t0, t1 = ZLG_BIT_TIMING[bitrate]
        cfg = _VciInitConfig(0, 0xFFFFFFFF, 0, 1, t0, t1, 0)
        if self.lib.VCI_InitCAN(*self.ch, ctypes.byref(cfg)) != 1 or self.lib.VCI_StartCAN(*self.ch) != 1:
            self.lib.VCI_CloseDevice(*self.dev)
            raise OSError('VCI_InitCAN/StartCAN 실패 (채널·속도 확인)')

    def close(self):
        time.sleep(0.02)  # 마지막 프레임이 나갈 시간
        self.lib.VCI_ResetCAN(*self.ch)
        self.lib.VCI_CloseDevice(*self.dev)

    def send(self, can_id, data):
        obj = _VciCanObj(ID=can_id, SendType=1, DataLen=len(data))
        obj.Data[:len(data)] = bytes(data)
        if self.lib.VCI_Transmit(*self.ch, ctypes.byref(obj), 1) != 1:
            raise OSError(f'VCI_Transmit 실패 (0x{can_id:03X})')

    def recv(self, timeout):
        end = time.monotonic() + max(0.0, timeout)
        while True:
            if self.pending:
                return self.pending.pop(0)
            n = self.lib.VCI_Receive(*self.ch, self.buf, 64, 0)
            if n == 0xFFFFFFFF or n > 64:
                raise OSError('VCI_Receive 실패 (USB 분리?)')
            for o in self.buf[:n]:
                if not (o.ExternFlag or o.RemoteFlag) and o.ID <= 0x7FF and o.DataLen <= 8:
                    self.pending.append((o.ID, bytes(o.Data[:o.DataLen])))
            if self.pending:
                continue
            if time.monotonic() >= end:
                return None
            time.sleep(0.0005)


def open_bus(backend='zlg', interface='can0', zlg_library='libusbcan.so', zlg_device_type=3, zlg_device_index=0,
             zlg_channel=0, bitrate=1000000):
    if backend == 'socketcan':
        return CanBus(interface)
    if backend == 'zlg':
        return ZlgCanBus(zlg_library, zlg_device_type, zlg_device_index, zlg_channel, bitrate)
    raise ValueError(f'CAN 방식은 zlg 또는 socketcan: {backend}')
