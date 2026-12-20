"""bringup 상태 모니터: 판단(evaluate)·진단 해석(parse_diagnostics)·배너(render)."""
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue

from airo_swerve_bringup import monitor as m

ALL_ACTIVE = {'joint_state_broadcaster': 'active', 'swerve_drive_controller': 'active'}
ENABLED = m.HardwareStatus(mode='ENABLED', message='ENABLED', device_errors=[])


def inputs(**kw):
    base = dict(elapsed=5.0, mock=False, lidar=True, hw=ENABLED, controllers=ALL_ACTIVE, scan_hz=10.4, odom_hz=50.0,
                was_ready=False)
    base.update(kw)
    return m.Inputs(**base)


def failing(checks):
    return [c.label for c in checks if not c.ok]


def test_ready_when_everything_is_up():
    state, checks = m.evaluate(inputs())
    assert state == 'ready'
    assert [c.label for c in checks] == ['모터', '컨트롤러', '라이다', '오도메트리']
    assert failing(checks) == []


def test_fault_is_an_error_even_during_startup():
    hw = m.HardwareStatus(mode='FAULT', message='FAULT: 응답 없음: RMD1(fl_steering_joint)',
                          device_errors=['조향 fl_steering_joint: 응답 없음'])
    state, checks = m.evaluate(inputs(elapsed=1.0, hw=hw))
    assert state == 'error'
    assert failing(checks) == ['모터'] and 'RMD1' in checks[0].detail
    text = m.render(state, checks, color=False)
    assert '/swerve_hardware/reset' in text
    assert '조향 fl_steering_joint: 응답 없음' in text


def test_missing_parts_wait_during_startup_then_error():
    assert m.evaluate(inputs(elapsed=3.0, hw=None, controllers=None, scan_hz=None, odom_hz=None))[0] == 'starting'
    waiting = m.HardwareStatus(mode='WAITING', message='WAITING: 응답 대기', device_errors=[])
    assert m.evaluate(inputs(elapsed=3.0, hw=waiting))[0] == 'starting'
    state, checks = m.evaluate(inputs(elapsed=25.0, scan_hz=None))
    assert state == 'error' and failing(checks) == ['라이다']


def test_inactive_controller_is_named():
    ctrl = {'joint_state_broadcaster': 'active', 'swerve_drive_controller': 'inactive'}
    state, checks = m.evaluate(inputs(elapsed=25.0, controllers=ctrl))
    assert state == 'error' and failing(checks) == ['컨트롤러']
    assert 'swerve_drive_controller' in checks[1].detail


def test_mock_and_no_lidar_skip_those_checks():
    state, checks = m.evaluate(inputs(mock=True, lidar=False, hw=None, scan_hz=None))
    assert state == 'ready'
    assert [c.label for c in checks] == ['모터', '컨트롤러', '오도메트리']
    assert 'mock' in checks[0].detail


def test_parse_diagnostics_reads_mode_and_device_errors():
    def st(name, level, message, **values):
        return DiagnosticStatus(name=name, level=level, message=message,
                                values=[KeyValue(key=k, value=v) for k, v in values.items()])
    arr = DiagnosticArray(status=[
        st('airo_swerve: 하드웨어', DiagnosticStatus.ERROR, 'FAULT: 응답 없음', mode='FAULT'),
        st('airo_swerve: 조향 fl_steering_joint', DiagnosticStatus.ERROR, '응답 없음'),
        st('airo_swerve: 바퀴 fl_wheel_joint', DiagnosticStatus.OK, '정상'),
    ])
    hw = m.parse_diagnostics(arr)
    assert (hw.mode, hw.message) == ('FAULT', 'FAULT: 응답 없음')
    assert hw.device_errors == ['조향 fl_steering_joint: 응답 없음']
    assert m.parse_diagnostics(DiagnosticArray()) is None


def test_banners():
    ready = m.render('ready', m.evaluate(inputs())[1], color=False)
    assert 'READY' in ready and '█████╗' in ready and '\033[' not in ready
    assert '\033[1;32m' in m.render('ready', m.evaluate(inputs())[1])
    error = m.render('error', m.evaluate(inputs(elapsed=25.0, scan_hz=None))[1], color=False)
    assert 'ERROR' in error and '라이다' in error and '/dev/rplidar' in error


def test_losing_something_after_ready_is_an_error_even_within_startup_grace():
    state, checks = m.evaluate(inputs(elapsed=8.0, scan_hz=None, was_ready=True))
    assert state == 'error' and failing(checks) == ['라이다']
    assert m.evaluate(inputs(elapsed=8.0, scan_hz=None, was_ready=False))[0] == 'starting'
