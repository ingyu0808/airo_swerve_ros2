"""bringup 상태 모니터: 정상 부팅이면 터미널에 초록 AIRO READY, 문제가 있으면 빨간 ERROR와 원인을 띄운다.

확인 항목 (상태가 바뀔 때만 출력한다)
  모터        /diagnostics의 'airo_swerve: 하드웨어' mode = ENABLED (mock이면 건너뜀)
  컨트롤러    controller_manager에서 joint_state_broadcaster, swerve_drive_controller가 active
  라이다      /scan이 1초 안에 들어옴 (lidar:=false면 건너뜀)
  오도메트리  /odom이 1초 안에 들어옴
시작 후 startup_grace(20초) 동안은 기다리고, 그 뒤에도 안 되면 ERROR. 모터 FAULT와 READY 이후의 문제는 바로 ERROR.
READY는 모든 항목이 READY_HOLD(1.5초) 동안 계속 정상일 때 띄운다 (주기를 제대로 재고, 깜빡임을 막는다).
"""
from collections import deque
from dataclasses import dataclass, field
import time
from typing import Dict, List, Optional, Tuple
import unicodedata

EXPECTED_CONTROLLERS = ('joint_state_broadcaster', 'swerve_drive_controller')
HARDWARE_STATUS_NAME = 'airo_swerve: 하드웨어'
DEVICE_PREFIX = 'airo_swerve: '

AIRO_ART = [
    ' █████╗ ██╗██████╗  ██████╗ ',
    '██╔══██╗██║██╔══██╗██╔═══██╗',
    '███████║██║██████╔╝██║   ██║',
    '██╔══██║██║██╔══██╗██║   ██║',
    '██║  ██║██║██║  ██║╚██████╔╝',
    '╚═╝  ╚═╝╚═╝╚═╝  ╚═╝ ╚═════╝ ',
]
ERROR_ART = [
    '███████╗██████╗ ██████╗  ██████╗ ██████╗ ',
    '██╔════╝██╔══██╗██╔══██╗██╔═══██╗██╔══██╗',
    '█████╗  ██████╔╝██████╔╝██║   ██║██████╔╝',
    '██╔══╝  ██╔══██╗██╔══██╗██║   ██║██╔══██╗',
    '███████╗██║  ██║██║  ██║╚██████╔╝██║  ██║',
    '╚══════╝╚═╝  ╚═╝╚═╝  ╚═╝ ╚═════╝ ╚═╝  ╚═╝',
]
GREEN, RED, YELLOW = '1;32', '1;31', '1;33'
READY_HOLD = 1.5  # [s]


@dataclass
class HardwareStatus:
    mode: str                 # ENABLED / WAITING / FAULT
    message: str              # 'FAULT: 응답 없음: ...' 등
    device_errors: List[str]  # ERROR 수준인 장치: '조향 fl_steering_joint: 응답 없음'


@dataclass
class Inputs:
    elapsed: float                         # 모니터 시작 후 [s]
    mock: bool
    lidar: bool
    hw: Optional[HardwareStatus]           # None: 최근 진단 없음
    controllers: Optional[Dict[str, str]]  # None: controller_manager 응답 없음
    scan_hz: Optional[float]               # None: 최근 1초 안에 /scan 없음
    odom_hz: Optional[float]
    was_ready: bool = False                # 이미 READY(또는 ERROR)를 띄웠다: 이후 문제는 유예 없이 ERROR


@dataclass
class Check:
    label: str
    ok: bool
    detail: str
    extra: List[str] = field(default_factory=list)
    hint: str = ''


def _level(status) -> int:
    # rclpy의 DiagnosticStatus.level은 bytes (b'\x02')
    lvl = status.level
    return lvl[0] if isinstance(lvl, (bytes, bytearray)) else int(lvl)


def parse_diagnostics(msg) -> Optional[HardwareStatus]:
    """하드웨어 플러그인이 내는 DiagnosticArray → HardwareStatus (하드웨어 항목이 없으면 None)."""
    top = next((s for s in msg.status if s.name == HARDWARE_STATUS_NAME), None)
    if top is None:
        return None
    mode = next((kv.value for kv in top.values if kv.key == 'mode'), '')
    errors = [f'{s.name[len(DEVICE_PREFIX):] if s.name.startswith(DEVICE_PREFIX) else s.name}: {s.message}'
              for s in msg.status if s is not top and _level(s) >= 2]
    return HardwareStatus(mode=mode, message=top.message, device_errors=errors)


def evaluate(inp: Inputs, startup_grace: float = 20.0) -> Tuple[str, List[Check]]:
    """→ ('starting' | 'ready' | 'error', 항목별 결과)."""
    checks = []
    hard_error = False
    if inp.mock:
        checks.append(Check('모터', True, 'mock (실물 모터 없음)'))
    elif inp.hw is None:
        checks.append(Check('모터', False, '하드웨어 진단(/diagnostics) 없음',
                            hint='ros2_control_node가 죽지 않았는지 위쪽 로그를 확인하세요'))
    elif inp.hw.mode == 'ENABLED':
        checks.append(Check('모터', True, 'ENABLED (조향 4 · 구동 4 정상)'))
    else:
        hard_error = inp.hw.mode == 'FAULT'
        hint = ('원인 해결 후 재개: ros2 service call /swerve_hardware/reset std_srvs/srv/Trigger'
                if hard_error else 'CAN·RS485 연결, 모터 전원, E-stop을 확인하세요')
        checks.append(Check('모터', False, inp.hw.message, extra=inp.hw.device_errors[:8], hint=hint))

    if inp.controllers is None:
        checks.append(Check('컨트롤러', False, 'controller_manager 응답 없음',
                            hint='ros2_control_node 로그를 확인하세요'))
    else:
        bad = [f'{n}: {inp.controllers.get(n, "없음")}' for n in EXPECTED_CONTROLLERS
               if inp.controllers.get(n) != 'active']
        checks.append(Check('컨트롤러', not bad, ', '.join(bad) if bad else
                            f'{len(EXPECTED_CONTROLLERS)}/{len(EXPECTED_CONTROLLERS)} active',
                            hint='spawner·controller_manager 로그를 확인하세요' if bad else ''))

    if inp.lidar:
        checks.append(Check('라이다', inp.scan_hz is not None,
                            f'/scan {inp.scan_hz:.1f} Hz' if inp.scan_hz is not None else '/scan 없음',
                            hint='' if inp.scan_hz is not None else
                            '/dev/rplidar USB 연결·전원과 sllidar_node 로그를 확인하세요'))

    checks.append(Check('오도메트리', inp.odom_hz is not None,
                        f'/odom {inp.odom_hz:.0f} Hz' if inp.odom_hz is not None else '/odom 없음',
                        hint='' if inp.odom_hz is not None else 'swerve_drive_controller가 active인지 확인하세요'))

    if all(c.ok for c in checks):
        return 'ready', checks
    if hard_error or inp.was_ready or inp.elapsed >= startup_grace:
        return 'error', checks
    return 'starting', checks


def _width(text: str) -> int:
    return sum(2 if unicodedata.east_asian_width(ch) in 'WF' else 1 for ch in text)


def render(state: str, checks: List[Check], recovered: bool = False, color: bool = True) -> str:
    def paint(code, text):
        return f'\033[{code}m{text}\033[0m' if color else text

    tint = GREEN if state == 'ready' else RED if state == 'error' else YELLOW
    rule = paint(tint, '═' * 60)
    lines = ['', rule]
    if state == 'ready':
        lines += [paint(GREEN, '   ' + row) for row in AIRO_ART]
        lines.append(paint(GREEN, '   READY' + ('  (복구됨)' if recovered else '') + '  정상 부팅, 명령 대기 중'))
    elif state == 'error':
        lines += [paint(RED, '   ' + row) for row in ERROR_ART]
        lines.append(paint(RED, '   ERROR  bringup에 문제가 있습니다. ✘ 항목을 확인하세요'))
    else:
        lines.append(paint(YELLOW, '   AIRO 시작 중...'))
    lines.append('')
    for c in checks:
        mark = paint(GREEN, '✔') if c.ok else paint(RED, '✘')
        label = c.label + ' ' * max(0, 11 - _width(c.label))
        lines.append(f'   {mark} {label} {c.detail if c.ok else paint(RED, c.detail)}')
        lines += [f'       · {e}' for e in c.extra]
    hints = [c.hint for c in checks if not c.ok and c.hint]
    if state == 'ready':
        hints = ['조종: ros2 run teleop_twist_keyboard teleop_twist_keyboard  (Shift+키 = 옆 이동)']
    if hints:
        lines.append('')
        lines += [paint(YELLOW, f'   → {h}') for h in hints]
    lines.append(rule)
    return '\n'.join(lines)


class _Rate:
    """최근 window초 안의 수신 시각으로 주기를 낸다. 마지막 수신이 stale초보다 오래면 None."""

    def __init__(self, window=2.0, stale=1.0):
        self.window, self.stale = window, stale
        self.stamps = deque()

    def tick(self, now):
        self.stamps.append(now)
        while self.stamps and now - self.stamps[0] > self.window:
            self.stamps.popleft()

    def hz(self, now):
        if not self.stamps or now - self.stamps[-1] > self.stale:
            return None
        if len(self.stamps) < 2:
            return 0.0
        return (len(self.stamps) - 1) / max(self.stamps[-1] - self.stamps[0], 1e-6)


def main(args=None):
    import rclpy
    from controller_manager_msgs.srv import ListControllers
    from diagnostic_msgs.msg import DiagnosticArray
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    rclpy.init(args=args)
    node = rclpy.create_node('bringup_monitor')
    mock = node.declare_parameter('mock', False).value
    lidar = node.declare_parameter('lidar', True).value
    grace = node.declare_parameter('startup_grace', 20.0).value

    start = time.monotonic()
    scan, odom = _Rate(), _Rate()
    hw = {'status': None, 'time': 0.0}
    ctrl = {'states': None, 'time': 0.0, 'future': None, 'sent': 0.0}

    def on_diag(msg):
        status = parse_diagnostics(msg)
        if status is not None:
            hw['status'], hw['time'] = status, time.monotonic()

    node.create_subscription(DiagnosticArray, '/diagnostics', on_diag, 10)
    node.create_subscription(LaserScan, '/scan', lambda _: scan.tick(time.monotonic()), qos_profile_sensor_data)
    node.create_subscription(Odometry, '/odom', lambda _: odom.tick(time.monotonic()), 10)
    client = node.create_client(ListControllers, '/controller_manager/list_controllers')

    shown = {'state': None, 'sig': None, 'was_error': False, 'ok_since': None}
    print(f'\n\033[{YELLOW}m   AIRO 시작 중... 모터 점검 · 컨트롤러 · {"라이다 · " if lidar else ""}odom 확인 '
          f'(최대 {grace:.0f}초)\033[0m\n', flush=True)

    def poll_controllers(now):
        fut = ctrl['future']
        if fut is not None and fut.done():
            try:
                ctrl['states'] = {c.name: c.state for c in fut.result().controller}
                ctrl['time'] = now
            except Exception:  # noqa: BLE001  서비스 오류는 '응답 없음'으로 본다
                pass
            ctrl['future'] = None
        if ctrl['future'] is None and now - ctrl['sent'] >= 1.0 and client.service_is_ready():
            ctrl['future'], ctrl['sent'] = client.call_async(ListControllers.Request()), now
        elif ctrl['future'] is not None and now - ctrl['sent'] > 3.0:
            ctrl['future'] = None  # 응답이 안 오면 다시 보낸다

    def tick():
        now = time.monotonic()
        poll_controllers(now)
        inp = Inputs(
            elapsed=now - start, mock=mock, lidar=lidar,
            hw=hw['status'] if now - hw['time'] <= 3.0 else None,
            controllers=ctrl['states'] if now - ctrl['time'] <= 3.0 else None,
            scan_hz=scan.hz(now), odom_hz=odom.hz(now), was_ready=shown['state'] is not None)
        state, checks = evaluate(inp, grace)
        if state == 'ready':
            shown['ok_since'] = shown['ok_since'] or now
            if now - shown['ok_since'] < READY_HOLD:
                return
        else:
            shown['ok_since'] = None
        sig = tuple((c.label, c.ok, '' if c.ok else c.detail) for c in checks)
        if state == 'starting' or (state == shown['state'] and (state == 'ready' or sig == shown['sig'])):
            return
        print(render(state, checks, recovered=state == 'ready' and shown['was_error']), flush=True)
        shown.update(state=state, sig=sig, was_error=shown['was_error'] or state == 'error')

    node.create_timer(0.5, tick)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0
