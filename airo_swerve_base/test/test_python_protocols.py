"""파이썬 프로토콜(가짜 장치·설정 도구가 씀)이 C++과 같은 바이트를 내는지 같은 예제로 확인한다."""
from airo_swerve_base import md, rmd
from airo_swerve_base.rmd_setup import update_offsets_text


def test_md_examples():
    # 실물 MD400T를 돌린 시험 프로그램(실물 시험 프로그램)의 기대 바이트
    assert md.request_pid(1, md.PID_MODEL) == bytes((183, 184, 1, 4, 1, 205, 190))
    assert md.pnt_velocity_command(2, -200, 200) == bytes((183, 184, 2, 207, 7, 1, 56, 255, 1, 200, 0, 0, 184))
    assert md.set_comm_watch(1, 5) == bytes((183, 184, 1, 185, 2, 5, 0, 208))
    # 공식 ROS1 노드 예 (PC MID 172, 응답 요청)
    assert md.pnt_velocity_command(1, 100, -100, reply=True, pc_mid=md.MID_PC) == \
        bytes.fromhex('B7AC01CF07016400019CFF02C3')
    assert md.command(1, md.CMD_ALARM_RESET, pc_mid=md.MID_PC) == bytes.fromhex('B7AC010A010889')


def test_md_startup_checks():
    ok = {79: 5, 21: 15, 65: 15, 156: 4096, 170: 4096, 46: 1, 82: 0, 71: 0, 185: 5}
    assert md.check_startup_params(1, ok) == []
    bad = {**ok, 185: 0}
    assert any('PID 185 = 0' in p for p in md.check_startup_params(2, bad))
    hall = md.check_startup_params(1, {**ok, 46: 0})   # 위치를 홀 센서로 센다 (한 바퀴 90)
    assert any('PID 46 = 0' in p and 'md_setup encoder' in p for p in hall)
    assert md.is_md400t(b'MD400T\0\0') == (True, 'MD400T')
    assert md.is_md400t(b'MD200T')[0] is False


def test_md_parser_round_trip_with_noise():
    payload = md.main_data_payload([(28, 12, 0, 123456), (-28, -7, 0x81, -654321)])
    pkt = md.build_packet(md.MID_PC_MMI, md.MID_DRIVER, 2, md.PID_PNT_MAIN_DATA, payload)
    p = md.Parser()
    p.feed(b'\x00\xff\x13' + md.pnt_velocity_command(2, 28, -28) + pkt[:7])
    first = list(p.packets())
    p.feed(pkt[7:])
    got = first + list(p.packets())
    assert [x.tmid for x in got] == [md.MID_PC_MMI, md.MID_DRIVER]
    ch = md.parse_main_data(got[1].data)
    assert ch[0] == {'rpm': 28, 'current': 12, 'state': 0, 'position': 123456}
    assert ch[1]['position'] == -654321 and md.state_string(ch[1]['state']) == '알람, 스톨'


def test_rmd_examples():
    assert rmd.absolute_position(9000, 360) == bytes([0xA4, 0, 0x68, 0x01, 0x28, 0x23, 0, 0])
    assert rmd.absolute_position(-9000, 500) == bytes([0xA4, 0, 0xF4, 0x01, 0xD8, 0xDC, 0xFF, 0xFF])
    assert rmd.comm_watchdog(300) == bytes([0xB3, 0, 0, 0, 0x2C, 0x01, 0, 0])
    assert rmd.parse_multi_turn_angle(bytes([0x92, 0, 0, 0, 0xD8, 0xDC, 0xFF, 0xFF])) == -9000
    st = rmd.parse_status1(bytes([0x9A, 0x28, 0x2A, 0x00, 0xE0, 0x01, 0x04, 0x00]))
    assert abs(st['voltage'] - 48.0) < 1e-9 and rmd.error_string(st['error']) == '저전압'


def test_calibration_rewrites_only_offsets_and_keeps_comments():
    text = (
        '# 주석은 남는다\n'
        'modules:\n'
        '  fl: {rmd_id: 1, steering_direction: 1, steering_zero_offset_deg: 0.0, md_id: 1, md_channel: 1, wheel_direction: 1}\n'
        '  fr: {rmd_id: 2, steering_direction: 1, steering_zero_offset_deg: -3.5, md_id: 1, md_channel: 2, wheel_direction: -1}\n'
    )
    out = update_offsets_text(text, {'fl': 12.345, 'fr': -179.9})
    assert '# 주석은 남는다' in out
    assert 'steering_zero_offset_deg: 12.35, md_id: 1, md_channel: 1' in out
    assert 'steering_zero_offset_deg: -179.90, md_id: 1, md_channel: 2' in out
