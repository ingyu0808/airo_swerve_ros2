"""MD400T 구동 드라이버 점검 도구 (RS485). bringup을 끈 상태에서 쓴다.

    md_setup scan                       # 속도·ID를 바꿔 가며 응답하는 드라이버 찾기
    md_setup check                      # 모델명·설정 점검 (시험 프로그램과 같은 기준, 읽기만)
    md_setup watchdog                   # 통신 감시(PID 185)가 0.3~1.0 s 밖이면 0.5 s로 쓰고 다시 읽기
    md_setup encoder                    # 위치를 엔코더로 세기(PID 46 = 1). 엔코더 배선·JUMP_E 스위치를 먼저 확인
    md_setup baud 115200                # 통신 속도(PID 135, MDROBOT 안내). 실물 MD400T-FOC V7.x에선 써도 안 바뀌었다(2026-12-20)
    md_setup status 1                   # ID 1의 두 채널 rpm·전류·상태·엔코더
    md_setup spin 1 1 5 --seconds 2     # ID 1 MOT1을 5 rpm으로 2초 (바퀴 띄우고 방향 확인)
    md_setup reset-alarm 1

통신 방식과 점검 기준은 실물에서 돌려 본 시험 프로그램(MD400T·RMD 실물 시험 프로그램)과 같다:
19200 bps, PID 207(응답 없음) → PID 4로 210 요청, PID 79=5, 21·65=15, 156·170=4096, 46=1, 82=0, 71=0/1, 185=3~10.
ID 변경은 제조사 프로그램(MDAS)에서 한다. 통신 속도는 `baud`로 바꾸고 hardware.yaml의 rs485_baudrate도 같이 바꾼다.
속도를 모르게 되면 `md_setup scan`으로 찾는다 (최후 수단: 매뉴얼의 DIP_SW 초기화 → 19200·ID 1).

공통 옵션: --port, --baud (기본: bringup의 hardware.yaml), --ids (기본 1 2)
"""
import argparse
import sys
import time

from airo_swerve_base import hwconfig, md
from airo_swerve_base.md import Bus


def print_main(dev_id, chans):
    for c, ch in enumerate(chans, start=1):
        print(f'ID {dev_id} MOT{c}: {ch["rpm"]:5d} rpm, 전류 {ch["current"] / 10:5.1f} A, '
              f'엔코더 {ch["position"]:10d}, 상태: {md.state_string(ch["state"])}')


def cmd_scan(args):
    found = []
    for baud in args.bauds:
        try:
            bus = Bus(args.port, baud)
        except (OSError, ValueError) as e:
            print(f'시리얼 포트 오류 ({args.port}): {e}')
            return 2
        for i in range(1, args.max_id + 1):
            raw = bus.query(i, md.PID_MODEL, timeout=0.08)
            if raw is not None:
                ok, name = md.is_md400t(raw)
                found.append((baud, i))
                print(f'{baud} bps, ID {i}: 모델 {name!r}{"" if ok else " (MD400T 아님?)"}')
        bus.close()
    print(f'응답: {found if found else "없음 (배선 RJ45 4번 485−·5번 485+, MDAS 연속 송신 끄기 확인)"}')
    return 0 if found else 1


def with_bus(fn):
    def run(args):
        bus = Bus(args.port, args.baud)
        try:
            return fn(bus, args)
        finally:
            bus.close()
    return run


@with_bus
def cmd_check(bus, args):
    rc = 0
    for dev_id in args.ids:
        name, values, problems = bus.inspect(dev_id)
        shown = ', '.join(f'{pid}={v}' for pid, v in values.items())
        print(f'ID {dev_id}: 모델 {name!r}, 설정 {shown}')
        for p in problems:
            print(f'  문제: {p}')
        if not problems:
            print('  정상')
        rc |= 1 if problems else 0
    return rc


@with_bus
def cmd_watchdog(bus, args):
    """시험 프로그램과 같이: 범위(3~10) 밖일 때만 5(0.5 s)로 쓰고 다시 읽어 확인한다"""
    for dev_id in args.ids:
        chans = bus.main_data(dev_id)
        if chans is None:
            print(f'ID {dev_id} 응답 없음')
            return 1
        if any(ch['rpm'] for ch in chans):
            print(f'ID {dev_id}가 돌고 있다. 멈춘 뒤 다시 한다.')
            return 1
    rc = 0
    for dev_id in args.ids:
        raw = bus.query(dev_id, md.PID_COM_WATCH_DELAY)
        if raw is None or len(raw) != 2:
            print(f'ID {dev_id}: PID 185 읽기 실패')
            rc = 1
            continue
        ticks = int.from_bytes(raw, 'little')
        if 3 <= ticks <= 10:
            print(f'ID {dev_id}: 통신 감시 {ticks * 100} ms, 이미 범위 안이라 그대로 둔다')
            continue
        bus.send(md.set_comm_watch(dev_id, 5))
        time.sleep(0.18)
        again = bus.query(dev_id, md.PID_COM_WATCH_DELAY)
        ok = again == b'\x05\x00'
        print(f'ID {dev_id}: 통신 감시 {ticks * 100} ms → 500 ms {"확인" if ok else "재확인 실패"}')
        rc |= 0 if ok else 1
    print('바퀴를 띄우고 spin 중에 RS485 선을 뽑아 0.5초 안에 멈추는지 따로 확인한다.')
    return rc


@with_bus
def cmd_status(bus, args):
    chans = bus.main_data(args.id)
    if chans is None:
        print(f'ID {args.id} 응답 없음 ({args.port} @ {args.baud})')
        return 1
    print_main(args.id, chans)
    return 0


@with_bus
def cmd_spin(bus, args):
    if abs(args.rpm) > args.limit:
        print(f'시험 속도는 ±{args.limit} rpm 이내 (--limit으로 바꾼다)')
        return 2
    rpm = [0, 0]
    rpm[args.channel - 1] = args.rpm
    end = time.monotonic() + args.seconds
    try:
        while time.monotonic() < end:
            bus.send(md.pnt_velocity_command(args.id, rpm[0], rpm[1]))
            chans = bus.main_data(args.id)
            if chans:
                ch = chans[args.channel - 1]
                print(f'\rMOT{args.channel}: {ch["rpm"]:5d} rpm, 엔코더 {ch["position"]:10d}, '
                      f'상태 {md.state_string(ch["state"])}   ', end='', flush=True)
            time.sleep(0.05)
    finally:
        for _ in range(2):
            bus.send(md.pnt_velocity_command(args.id, 0, 0))
        print('\n정지 명령 보냄')
    return 0


@with_bus
def cmd_encoder(bus, args):
    """PID 46(USE_ENC_POSI)이 1이 아니면 1로 쓴다. 0이면 PID 210 위치가 홀 센서(한 바퀴 90)로 나온다.
    쓴 직후 다시 읽으면 0이 나올 수 있다(실물 확인): 드라이버 전원을 껐다 켠 뒤 `md_setup check`로 확인한다."""
    for dev_id in args.ids:
        chans = bus.main_data(dev_id)
        if chans is None:
            print(f'ID {dev_id} 응답 없음')
            return 1
        if any(ch['rpm'] for ch in chans):
            print(f'ID {dev_id}가 돌고 있다. 멈춘 뒤 다시 한다.')
            return 1
    for dev_id in args.ids:
        raw = bus.query(dev_id, md.PID_USE_ENC_POSI)
        if raw == b'\x01':
            print(f'ID {dev_id}: 이미 엔코더 위치(PID 46 = 1)')
            continue
        bus.send(md.build_packet(md.MID_DRIVER, bus.pc_mid, dev_id, md.PID_USE_ENC_POSI, b'\x01'))
        time.sleep(0.18)
        print(f'ID {dev_id}: PID 46 {raw.hex() if raw else "읽기 실패"} → 1 씀. 드라이버 전원을 껐다 켠 뒤 '
              f'`md_setup check`로 46=1인지, `md_setup spin`으로 한 바퀴 ≈ 16384 카운트인지 확인')
    return 0


@with_bus
def cmd_baud(bus, args):
    """PID 135에 새 통신 속도 코드를 쓴다. 지금 속도(--baud)로 응답하는 드라이버만 쓴다."""
    code = md.BAUD_CODES[args.new_baud]
    for dev_id in args.ids:
        chans = bus.main_data(dev_id)
        if chans is None:
            print(f'ID {dev_id}가 {args.baud} bps로 응답 없음 (bringup이 포트를 쓰고 있나?)')
            return 1
        if any(ch['rpm'] for ch in chans):
            print(f'ID {dev_id}가 돌고 있다. 멈춘 뒤 다시 한다.')
            return 1
    for dev_id in args.ids:
        raw = bus.query(dev_id, md.PID_BAUD)
        bus.send(md.build_packet(md.MID_DRIVER, bus.pc_mid, dev_id, md.PID_BAUD, bytes([code])))
        time.sleep(0.18)
        print(f'ID {dev_id}: PID 135 {raw.hex() if raw else "읽기 실패"} → {code} ({args.new_baud} bps) 씀')
    print(f'드라이버 전원을 껐다 켠 뒤 `md_setup --baud {args.new_baud} check`로 확인하고 '
          f'hardware.yaml rs485_baudrate를 {args.new_baud}로 바꾼다')
    return 0


@with_bus
def cmd_reset_alarm(bus, args):
    bus.send(md.command(args.id, md.CMD_ALARM_RESET))
    time.sleep(0.1)
    chans = bus.main_data(args.id)
    if chans is None:
        print(f'ID {args.id} 응답 없음')
        return 1
    print_main(args.id, chans)
    return 0


def main(argv=None):
    pre = argparse.ArgumentParser(add_help=False)
    pre.add_argument('--config', default=None)
    known, _ = pre.parse_known_args(argv)
    cfg = hwconfig.load(known.config)
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--config', default=None, help='hardware.yaml (기본: bringup에 설치된 것)')
    ap.add_argument('--port', default=cfg.get('rs485_port', '/dev/swerve_rs485'))
    ap.add_argument('--baud', type=int, default=int(cfg.get('rs485_baudrate', md.DEFAULT_BAUD)))
    sub = ap.add_subparsers(dest='cmd', required=True)
    p = sub.add_parser('scan')
    p.add_argument('--bauds', type=int, nargs='+', default=[19200, 38400, 57600, 115200])
    p.add_argument('--max-id', type=int, default=4)
    for name in ('check', 'watchdog', 'encoder'):
        p = sub.add_parser(name)
        p.add_argument('--ids', type=int, nargs='+', default=[1, 2])
    p = sub.add_parser('baud')
    p.add_argument('new_baud', type=int, choices=sorted(md.BAUD_CODES))
    p.add_argument('--ids', type=int, nargs='+', default=[1, 2])
    p = sub.add_parser('status')
    p.add_argument('id', type=int)
    p = sub.add_parser('spin')
    p.add_argument('id', type=int)
    p.add_argument('channel', type=int, choices=[1, 2])
    p.add_argument('rpm', type=int)
    p.add_argument('--seconds', type=float, default=2.0)
    p.add_argument('--limit', type=int, default=10, help='허용 최대 rpm (시험 프로그램 기본 ±10)')
    p = sub.add_parser('reset-alarm')
    p.add_argument('id', type=int)
    args = ap.parse_args(argv)
    if args.cmd == 'scan':
        return cmd_scan(args)
    try:
        return {'check': cmd_check, 'watchdog': cmd_watchdog, 'encoder': cmd_encoder, 'baud': cmd_baud,
                'status': cmd_status,
                'spin': cmd_spin,
                'reset-alarm': cmd_reset_alarm}[args.cmd](args)
    except (OSError, ValueError) as e:
        print(f'시리얼 포트 오류 ({args.port}): {e}')
        return 2


if __name__ == '__main__':
    sys.exit(main())
