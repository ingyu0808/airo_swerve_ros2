"""RMD-X8 조향 모터 설정 도구 (ZLG USBCAN 또는 SocketCAN). bringup을 끈 상태에서 쓴다.

    rmd_setup scan                          # ID 1~32 응답 확인 (모델·전압·온도·오류)
    rmd_setup read --ids 1 2 3 4 [--watch]  # 다회전 각도(출력축 °)
    rmd_setup set-id 1 3                    # ID 1 → 3 (재시작 후 적용, 버스에 그 모터만 연결)
    rmd_setup watchdog 300 --ids 1 2 3 4    # 통신 끊김 보호 300 ms (0xB3, 응답이 보낸 값과 같아야 확인)
    rmd_setup jog 1 10 --speed 30           # ID 1을 출력축 절대각 10°로
    rmd_setup jog 1 10 --relative           # ID 1을 지금 각도에서 +10° (방향 확인용, 바퀴 띄우고)
    rmd_setup off --ids 1 2 3 4             # 출력 끄기 (0x80)
    rmd_setup calibrate --config <hardware.yaml> [--write]
        바퀴 4개를 직진(+x 방향)으로 정렬한 상태에서 현재 각도를 각 모듈의 steering_zero_offset_deg로 쓴다.

CAN 방식(--backend zlg|socketcan)과 ZLG 라이브러리·장치 번호의 기본값은 bringup의 hardware.yaml에서 읽는다.
공통 옵션: --config, --backend, --interface can0, --zlg-library, --zlg-device-type, --zlg-device-index, --zlg-channel
"""
import argparse
import re
import sys
import time

import yaml

from airo_swerve_base import hwconfig, rmd


def scan(bus, args):
    found = []
    for i in range(1, args.max_id + 1):
        data = bus.request(i, rmd.simple(rmd.READ_STATUS1), timeout=0.02)
        if data:
            st = rmd.parse_status1(data)
            found.append(i)
            print(f'ID {i:2d}: {bus.model(i) or "모델 응답 없음"}, {st["voltage"]:.1f} V, 모터 {st["motor_temperature"]}°C, '
                  f'MOS {st["mos_temperature"]}°C, 오류: {rmd.error_string(st["error"])}')
    print(f'응답한 모터: {found if found else "없음"}')
    return 0 if found else 1


def read_angles(bus, ids):
    out = {}
    for i in ids:
        data = bus.request(i, rmd.simple(rmd.READ_MULTI_TURN_ANGLE))
        out[i] = None if data is None else rmd.parse_multi_turn_angle(data) / 100.0
    return out


def cmd_read(bus, args):
    while True:
        angles = read_angles(bus, args.ids)
        print('  '.join(f'ID{i}: {"응답 없음" if a is None else f"{a:9.2f}°"}' for i, a in angles.items()), flush=True)
        if not args.watch:
            return 0 if all(a is not None for a in angles.values()) else 1
        time.sleep(0.2)


def cmd_set_id(bus, args):
    if not 1 <= args.new_id <= rmd.MAX_ID:
        print('새 ID는 1~32')
        return 2
    bus.request(args.old_id, rmd.simple(rmd.MOTOR_SHUTDOWN))
    if bus.request(args.old_id, rmd.set_can_id(args.new_id)) is None:
        print(f'ID {args.old_id} 응답 없음')
        return 1
    bus.send(rmd.COMMAND_BASE + args.old_id, rmd.simple(rmd.SYSTEM_RESET))
    time.sleep(1.0)
    ok = bus.request(args.new_id, rmd.simple(rmd.READ_STATUS1), timeout=0.2) is not None
    print(f'ID {args.old_id} → {args.new_id}: {"확인됨" if ok else "새 ID 응답 없음 (전원을 껐다 켜고 scan)"}')
    return 0 if ok else 1


def cmd_watchdog(bus, args):
    rc = 0
    for i in args.ids:
        frame = rmd.comm_watchdog(args.ms)
        reply = bus.request(i, frame)
        ok = reply == frame
        state = '확인' if ok else ('응답 없음' if reply is None else f'응답 불일치 {reply.hex(" ")}')
        print(f'ID {i}: 통신 끊김 보호 {args.ms} ms {state}')
        rc |= 0 if ok else 1
    return rc


def cmd_accel(bus, args):
    """위치 제어(0xA4) 가감속. 값 없이 부르면 읽기만. 쓰면 ROM에 남는다 (자주 쓰지 않는다)."""
    rc = 0
    kinds = (0, 1) if args.kinds is None else args.kinds
    for i in args.ids:
        if args.dps2 is not None:
            for k in kinds:
                frame = rmd.write_accel(k, args.dps2)
                if bus.request(i, frame) is None and bus.request(i, frame, timeout=0.2) is None:
                    print(f'ID {i}: {rmd.ACCEL_KINDS[k]} 쓰기 응답 없음')
                    rc = 1
            time.sleep(0.05)
        vals = []
        for k in range(4):
            r = bus.request(i, rmd.read_accel(k)) or bus.request(i, rmd.read_accel(k), timeout=0.2)
            vals.append('응답 없음' if r is None else f'{rmd.parse_accel(r)}')
        print(f'ID {i}: ' + ', '.join(f'{rmd.ACCEL_KINDS[k]} {v}' for k, v in enumerate(vals)) + ' °/s²')
    return rc


def cmd_jog(bus, args):
    start = read_angles(bus, [args.id])[args.id]
    if start is None:
        print('응답 없음')
        return 1
    target = start + args.deg if args.relative else args.deg
    # 실물 RMD는 전원 재투입 직후와 0x81 뒤 0xA4에 응답만 하고 움직이지 않는다 → 0x80으로 먼저 푼다
    bus.request(args.id, rmd.simple(rmd.MOTOR_SHUTDOWN))
    time.sleep(0.05)
    if bus.request(args.id, rmd.absolute_position(round(target * 100), args.speed)) is None:
        print('응답 없음')
        return 1
    time.sleep(abs(target - start) / max(args.speed, 1) + 0.5)
    print(f'ID {args.id}: {start:.2f}° → 현재 {read_angles(bus, [args.id])[args.id]:.2f}° (목표 {target:.2f}°)')
    return 0


def cmd_off(bus, args):
    for i in args.ids:
        ok = bus.request(i, rmd.simple(rmd.MOTOR_SHUTDOWN)) is not None
        print(f'ID {i}: {"출력 끔" if ok else "응답 없음"}')
    return 0


def update_offsets_text(text, offsets):
    """hardware.yaml의 주석을 살리며 modules.<m>.steering_zero_offset_deg 값만 바꾼다."""
    for module, value in offsets.items():
        pattern = re.compile(rf'^(\s*{module}:\s*\{{.*?steering_zero_offset_deg:\s*)([-+0-9.eE]+)', re.M)
        text, n = pattern.subn(lambda m: f'{m.group(1)}{value:.2f}', text)
        if n != 1:
            raise ValueError(f'{module}의 steering_zero_offset_deg 줄을 찾지 못했다 (한 줄짜리 {{...}} 형식이어야 한다)')
    return text


def cmd_calibrate(bus, args):
    with open(args.config) as fh:
        text = fh.read()
    cfg = yaml.safe_load(text)
    modules = cfg['modules']
    angles = read_angles(bus, [m['rmd_id'] for m in modules.values()])
    if any(a is None for a in angles.values()):
        print(f'응답 없는 모터가 있다: {angles}')
        return 1
    offsets = {}
    for name, m in modules.items():
        offsets[name] = angles[m['rmd_id']]
        print(f'{name}: RMD {m["rmd_id"]} 현재 {angles[m["rmd_id"]]:.2f}° → steering_zero_offset_deg '
              f'{m["steering_zero_offset_deg"]} → {offsets[name]:.2f}')
    new_text = update_offsets_text(text, offsets)
    if args.write:
        with open(args.config, 'w') as fh:
            fh.write(new_text)
        print(f'{args.config}에 썼다. colcon build(심볼릭 설치가 아니면) 후 bringup을 다시 띄운다.')
    else:
        print('--write를 붙이면 파일에 쓴다.')
    return 0


def main(argv=None):
    pre = argparse.ArgumentParser(add_help=False)
    pre.add_argument('--config', default=None)
    known, _ = pre.parse_known_args(argv)
    cfg = hwconfig.load(known.config)
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--config', default=None, help='hardware.yaml (기본: bringup에 설치된 것)')
    ap.add_argument('--backend', choices=['zlg', 'socketcan'], default=cfg.get('can_backend', 'zlg'))
    ap.add_argument('--interface', default=cfg.get('can_interface', 'can0'), help='SocketCAN 이름')
    ap.add_argument('--zlg-library', default=cfg.get('zlg_library', 'libusbcan.so'))
    ap.add_argument('--zlg-device-type', type=int, default=int(cfg.get('zlg_device_type', 3)))
    ap.add_argument('--zlg-device-index', type=int, default=int(cfg.get('zlg_device_index', 0)))
    ap.add_argument('--zlg-channel', type=int, default=int(cfg.get('zlg_channel', 0)))
    ap.add_argument('--bitrate', type=int, default=int(cfg.get('can_bitrate', 1000000)))
    sub = ap.add_subparsers(dest='cmd', required=True)
    p = sub.add_parser('scan')
    p.add_argument('--max-id', type=int, default=32)
    p = sub.add_parser('read')
    p.add_argument('--ids', type=int, nargs='+', default=[1, 2, 3, 4])
    p.add_argument('--watch', action='store_true')
    p = sub.add_parser('set-id')
    p.add_argument('old_id', type=int)
    p.add_argument('new_id', type=int)
    p = sub.add_parser('watchdog')
    p.add_argument('ms', type=int)
    p.add_argument('--ids', type=int, nargs='+', default=[1, 2, 3, 4])
    p = sub.add_parser('accel', help='위치 제어 가감속 읽기/쓰기 (°/s²)')
    p.add_argument('dps2', type=int, nargs='?', default=None, help='쓸 값 100~60000. 없으면 읽기만')
    p.add_argument('--kinds', type=int, nargs='+', choices=[0, 1, 2, 3], default=None,
                   help='0 위치가속 1 위치감속 2 속도가속 3 속도감속 (기본 0 1)')
    p.add_argument('--ids', type=int, nargs='+', default=[1, 2, 3, 4])
    p = sub.add_parser('jog')
    p.add_argument('id', type=int)
    p.add_argument('deg', type=float)
    p.add_argument('--speed', type=int, default=30, help='°/s')
    p.add_argument('--relative', action='store_true', help='지금 각도 기준 상대 이동')
    p = sub.add_parser('off')
    p.add_argument('--ids', type=int, nargs='+', default=[1, 2, 3, 4])
    p = sub.add_parser('calibrate')
    p.add_argument('--config', default=argparse.SUPPRESS, help='고칠 hardware.yaml')
    p.add_argument('--write', action='store_true')
    args = ap.parse_args(argv)
    if args.cmd == 'calibrate' and not args.config:
        print('calibrate는 고칠 파일을 --config로 준다 (예: --config ~/airo_ws/src/airo_swerve_ros2/airo_swerve_bringup/config/hardware.yaml)')
        return 2

    try:
        bus = rmd.open_bus(args.backend, args.interface, args.zlg_library, args.zlg_device_type,
                           args.zlg_device_index, args.zlg_channel, args.bitrate)
    except (OSError, ValueError) as e:
        where = f'ip link show {args.interface}' if args.backend == 'socketcan' else args.zlg_library
        print(f'CAN 열기 실패 ({args.backend}): {e} ({where})')
        return 2
    try:
        return {'scan': scan, 'read': cmd_read, 'set-id': cmd_set_id, 'watchdog': cmd_watchdog,
                'jog': cmd_jog, 'accel': cmd_accel, 'off': cmd_off, 'calibrate': cmd_calibrate}[args.cmd](bus, args)
    except KeyboardInterrupt:
        return 0
    finally:
        bus.close()


if __name__ == '__main__':
    sys.exit(main())
