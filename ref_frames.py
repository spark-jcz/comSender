#!/usr/bin/env python3
"""
ref_frames.py -- 协议 v1.1 参考帧生成器（独立于 C 实现的第二份实现）

用途：与 ./tx_test --once 的输出逐字节对照。两份实现独立编写，
      若两边 HEX 完全一致，基本可以确认打包逻辑无误。

用法:
    python3 ref_frames.py                          # 打印四类示例帧 + 逐字节表
    python3 ref_frames.py <json>                   # 用指定航迹文件生成 0x02 帧
    python3 ref_frames.py <json> --scenario none   # 复刻 tx_test 的图像场景
    python3 ref_frames.py <json> --diff out.txt    # 与 tx_test 输出自动比对

--scenario 必须与 tx_test 的 --scenario 保持一致，否则 0x03 帧内容天然不同，
无法逐字节比较。取值：motion（默认）| none | static-right | static-down |
static-center。--once 里的图像帧取 t=0 时刻。

退出码：0 全部一致；1 有差异；2 参数错误。
"""
import json
import math
import struct
import sys

FRAME_LEN = 74
TS = 1234
STATUS_ALL = 0x0F
SEQ = 42
SPEED_CMS = 200
SCENARIOS = ('motion', 'none', 'static-right', 'static-down', 'static-center')


def finish(frame: bytearray) -> bytes:
    """填偏移 73 的补码校验和"""
    s = sum(frame[:73]) & 0xFF
    frame[73] = ((~s) + 1) & 0xFF
    return bytes(frame)


def build(ftype: int, ts: int, payload: bytes) -> bytes:
    assert len(payload) == 62, len(payload)
    f = bytearray(FRAME_LEN)
    f[0] = 0xA5
    f[1] = 0xDA
    f[2:4] = struct.pack('<H', FRAME_LEN)
    f[4:8] = struct.pack('<I', ts)
    f[8] = 0x10          # 视觉端
    f[9] = 0x20          # 飞控
    f[10] = ftype
    f[11:73] = payload
    return finish(f)


def heartbeat(ts=TS, status=STATUS_ALL, seq=SEQ) -> bytes:
    p = bytearray(62)
    p[0] = status
    p[1] = 0xFF          # mode 未知
    p[2:4] = struct.pack('<H', seq)
    return build(0x01, ts, p)


def waypoints(wps, speed_cms=SPEED_CMS, ts=TS) -> bytes:
    assert len(wps) == 5, len(wps)
    p = bytearray(62)
    p[0:2] = struct.pack('<H', speed_cms)
    for i, (x, y, z) in enumerate(wps):
        p[2 + i * 12: 2 + i * 12 + 12] = struct.pack('<fff', x, y, z)
    return build(0x02, ts, p)


def image(valid: int, conf: int, corners, ts=TS) -> bytes:
    """corners: [(x,y)] * 4，顺序 TL TR BR BL"""
    p = bytearray(62)
    if valid:
        p[0] = 1
        p[1] = min(conf, 100)
        for i, (x, y) in enumerate(corners):
            p[2 + i * 4: 2 + i * 4 + 4] = struct.pack('<hh', x, y)
    return build(0x03, ts, p)


def check(frame: bytes) -> bool:
    return (frame[0], frame[1]) == (0xA5, 0xDA) and \
           struct.unpack_from('<H', frame, 2)[0] == 74 and \
           sum(frame) & 0xFF == 0


def hexstr(frame: bytes) -> str:
    return ' '.join(f'{b:02X}' for b in frame)


def annotate(frame: bytes, spans) -> None:
    """spans: [(起, 止, 说明)]，按整帧偏移"""
    for start, end, desc in spans:
        chunk = ' '.join(f'{b:02X}' for b in frame[start:end + 1])
        print(f'    [{start:2d}-{end:2d}] {chunk:<38} {desc}')


# ---------------- 复刻 tx_test.c 的 make_box() ----------------

def lround(v: float) -> int:
    """C 的 lround：四舍五入且远离零。不能直接用 round()，
    Python 的 round 是银行家舍入，-.5 的舍入方向会不一致。"""
    return int(math.floor(v + 0.5)) if v >= 0 else int(math.ceil(v - 0.5))


def make_box(t: float, scen: str):
    """返回 (corners 或 None, confidence)。逐行对照 tx_test.c 的 make_box。"""
    if scen == 'none':
        return None, 0

    if scen == 'static-right':
        cx, cy, w, h = 500.0, 0.0, 320.0, 180.0
    elif scen == 'static-down':
        cx, cy, w, h = 0.0, 300.0, 320.0, 180.0
    elif scen == 'static-center':
        cx, cy, w, h = 0.0, 0.0, 320.0, 180.0
    else:  # motion
        cx = 600.0 * math.sin(2.0 * math.pi * 0.20 * t)
        cy = 300.0 * math.sin(2.0 * math.pi * 0.13 * t + 0.7)
        w = 240.0 + 160.0 * math.sin(2.0 * math.pi * 0.07 * t)
        h = w * 9.0 / 16.0

    tl = (lround(cx - w / 2.0), lround(cy - h / 2.0))
    tr = (lround(cx + w / 2.0), lround(cy - h / 2.0))
    br = (lround(cx + w / 2.0), lround(cy + h / 2.0))
    bl = (lround(cx - w / 2.0), lround(cy + h / 2.0))
    # C 侧是 (uint8_t) 强制转换 = 向零截断，不是四舍五入
    conf = int(70.0 + 15.0 * (0.5 + 0.5 * math.sin(2.0 * math.pi * 0.5 * t)))
    return [tl, tr, br, bl], conf


# ---------------- 与 tx_test 输出比对 ----------------

def parse_hex_lines(path: str):
    """从 tx_test --once 的 stdout 里抠出所有以 A5 DA 开头的 74 字节帧"""
    frames = []
    with open(path, 'r', encoding='utf-8', errors='replace') as fh:
        for line in fh:
            s = line.strip()
            if not s.startswith('A5 DA'):
                continue
            try:
                b = bytes(int(x, 16) for x in s.split())
            except ValueError:
                continue
            if len(b) == FRAME_LEN:
                frames.append(b)
    return frames


def diff_frames(expect, got, names) -> int:
    print('==== 逐帧比对 ====')
    print(f'  参考帧 {len(expect)} 个 / 实测帧 {len(got)} 个')
    bad = 0
    for i in range(max(len(expect), len(got))):
        name = names[i] if i < len(names) else f'#{i + 1}'
        if i >= len(got):
            print(f'  [{i + 1}] {name:<18} 缺失——实测输出里没有这一帧')
            bad += 1
            continue
        if i >= len(expect):
            print(f'  [{i + 1}] {name:<18} 多余——参考侧没有对应帧')
            bad += 1
            continue
        if expect[i] == got[i]:
            print(f'  [{i + 1}] {name:<18} 一致')
            continue
        bad += 1
        off = next(j for j in range(FRAME_LEN) if expect[i][j] != got[i][j])
        print(f'  [{i + 1}] {name:<18} 不一致，首个差异在偏移 {off}: '
              f'期望 {expect[i][off]:02X} / 实测 {got[i][off]:02X}')
        for j in range(FRAME_LEN):
            if expect[i][j] != got[i][j]:
                print(f'        偏移 {j:2d}: 期望 {expect[i][j]:02X} / 实测 {got[i][j]:02X}')
    print()
    if bad == 0:
        print('结果：PASS（两套实现输出逐字节一致）')
        return 0
    print(f'结果：FAIL（{bad} 帧不一致）')
    return 1


DEFAULT_WP = [
    [10.017395, -5.391860, -32.995811],
    [63.372547, -47.730976, -40.406925],
    [59.470989, -116.934502, -26.065187],
    [70.828148, -113.570854, -0.313954],
    [343.598724, -105.124695, 3.218669],
]


def main() -> int:
    argv = sys.argv[1:]
    scenario = 'motion'
    diff_path = None
    json_path = None

    i = 0
    while i < len(argv):
        a = argv[i]
        if a == '--scenario':
            i += 1
            if i >= len(argv):
                print('错误：--scenario 后缺少取值', file=sys.stderr)
                return 2
            scenario = argv[i]
        elif a.startswith('--scenario='):
            scenario = a.split('=', 1)[1]
        elif a == '--diff':
            i += 1
            if i >= len(argv):
                print('错误：--diff 后缺少文件路径', file=sys.stderr)
                return 2
            diff_path = argv[i]
        elif a.startswith('--diff='):
            diff_path = a.split('=', 1)[1]
        elif a in ('-h', '--help'):
            print(__doc__)
            return 0
        elif a.startswith('-'):
            print(f'错误：未知参数 {a}', file=sys.stderr)
            return 2
        else:
            json_path = a
        i += 1

    if scenario not in SCENARIOS:
        print(f'错误：--scenario 只能是 {" / ".join(SCENARIOS)}', file=sys.stderr)
        return 2

    wps = DEFAULT_WP
    if json_path:
        with open(json_path, 'r', encoding='utf-8') as fh:
            obj = json.load(fh)
        wps = obj['waypoints']

    corners, conf = make_box(0.0, scenario)

    hb = heartbeat()
    wp = waypoints(wps)
    im = image(1, conf, corners) if corners else image(0, 0, None)
    im0 = image(0, 0, None)
    names = ['0x01 心跳', '0x02 航迹', f'0x03 图像({scenario})', '0x03 图像(无目标)']

    if diff_path:
        try:
            got = parse_hex_lines(diff_path)
        except OSError as exc:
            print(f'错误：读不到 {diff_path}：{exc}', file=sys.stderr)
            return 2
        return diff_frames([hb, wp, im, im0], got, names)

    print(f'==== 0x01 心跳 ts={TS} status=0x{STATUS_ALL:02X} seq={SEQ} ====')
    print('  ' + hexstr(hb))
    annotate(hb, [(0, 1, '帧头 A5 DA'), (2, 3, 'len=74'), (4, 7, 'ts'),
                  (8, 9, 'id 10/20'), (10, 10, 'type=01'),
                  (11, 11, 'status'), (12, 12, 'mode=FF'),
                  (13, 14, 'seq'), (73, 73, 'checksum')])
    print('  check =', check(hb))
    print()

    print(f'==== 0x02 航迹 speed={SPEED_CMS}cm/s ts={TS} ====')
    print('  ' + hexstr(wp))
    annotate(wp, [(0, 1, '帧头'), (2, 3, 'len=74'), (10, 10, 'type=02'),
                  (11, 12, f'speed_cms={SPEED_CMS}'), (13, 24, 'wp0 float32 xyz'),
                  (25, 36, 'wp1'), (37, 48, 'wp2'), (49, 60, 'wp3'),
                  (61, 72, 'wp4'), (73, 73, 'checksum')])
    print('  check =', check(wp))
    print()

    if corners:
        edge = f'TL{corners[0]} BR{corners[2]}'
        print(f'==== 0x03 图像 有目标 scenario={scenario} valid=1 conf={conf} {edge} ====')
    else:
        print(f'==== 0x03 图像 scenario={scenario} 无目标 valid=0 ====')
    print('  ' + hexstr(im))
    annotate(im, [(0, 1, '帧头'), (2, 3, 'len=74'), (10, 10, 'type=03'),
                  (11, 11, f'valid={1 if corners else 0}'),
                  (12, 12, f'conf={conf}'),
                  (13, 14, 'x_TL'), (15, 16, 'y_TL'),
                  (17, 18, 'x_TR'), (19, 20, 'y_TR'),
                  (21, 22, 'x_BR'), (23, 24, 'y_BR'),
                  (25, 26, 'x_BL'), (27, 28, 'y_BL'),
                  (29, 72, 'pad=0'), (73, 73, 'checksum')])
    print('  check =', check(im))
    print()

    print('==== 0x03 图像 无目标 valid=0 ====')
    print('  ' + hexstr(im0))
    print('  check =', check(im0))
    print()

    print('对照方法（图像帧数据源必须一致才能比较）：')
    print(f'  ./tx_test --once -j {json_path or "test_waypoints.json"} '
          f'--scenario {scenario} > out.txt')
    print(f'  python3 ref_frames.py {json_path or ""} '
          f'--scenario {scenario} --diff out.txt')
    print('  或直接：make test')
    return 0


if __name__ == '__main__':
    sys.exit(main())
