"""USART1 只读采集、文本监视和 GS01 离线分析。"""
import argparse
import math
import re
import struct
import time
import zlib
from collections import defaultdict, namedtuple
from pathlib import Path
from statistics import median

PACKET = struct.Struct("<4s11I20fI")
STATUS_LINE = re.compile(rb"(?:OK|\[GS-ERR\] E[0-9]{2} [^\r\n]{1,496})\r\n")
LEN_MIN_MM, LEN_MAX_MM = 175, 330
STAGES = ("待机", "收腿", "后摆", "待确认", "伸腿", "缩腿", "回落", "回初始长度",
          "卸力", "组完成", "中断", "全部完成")
FAULTS = ("无", "停机", "遥控超时", "关节反馈", "姿态", "几何或速度", "跟踪偏差",
          "阶段超时", "持续限幅", "周期超时")
GROUPS = ("A 左腿自由接地", "B 左腿固定离地", "C 右腿自由接地", "D 右腿固定离地")
FIELDS = """seq ms small_ms big_ms cmd_ms attempt group stage cycle fault limited
length ref_len speed ref_speed phi ref_phi omega pitch roll small big fb_small fb_big
cmd_small cmd_big fb_force fb_moment cmd_force cmd_moment beta""".split()
Frame = namedtuple("Frame", FIELDS)


def decode(buf):
    """校验失败后重新搜索帧头，允许串口在帧内接入。"""
    while len(buf) >= PACKET.size:
        start = buf.find(b"GS01")
        if start < 0:
            del buf[:-3]
            break
        del buf[:start]
        if len(buf) < PACKET.size:
            break
        row = PACKET.unpack_from(buf)
        if zlib.crc32(buf[:PACKET.size-4]) != row[-1]:
            del buf[0]
            continue
        del buf[:PACKET.size]
        yield Frame(*row[1:-1])


def collect(port, path):
    import serial
    buf, prev, errors = bytearray(), None, 0
    tail = b""
    with serial.Serial(port, 2000000, timeout=.2) as dev, path.open("xb") as raw:
        print("USART1 已打开，等待 GS01。确认收到 A 组待机帧后再启动实验。", flush=True)
        last_valid = time.monotonic()
        warned = False
        try:
            while True:
                chunk = dev.read(4096)
                if not warned and time.monotonic() - last_valid > 3:
                    print("连续 3 秒未收到有效 GS01。请检查采集模式、串口及连线。", flush=True)
                    warned = True
                if not chunk:
                    continue
                raw.write(chunk)
                raw.flush()
                buf.extend(chunk)
                for f in decode(buf):
                    if prev is None or warned:
                        print("已收到有效 GS01，正在保存 capture.bin。", flush=True)
                    last_valid, warned = time.monotonic(), False
                    if prev and (f.seq - prev.seq) % 2**32 != 1:
                        errors += 1
                    if not prev or (prev.stage, prev.group, prev.cycle) != (f.stage, f.group, f.cycle):
                        print(f"{f.ms/1000:8.2f}s  {GROUPS[f.group]}  第{f.cycle}轮  "
                              f"{STAGES[f.stage]}  {FAULTS[f.fault]}  序号异常 {errors}", flush=True)
                    prev = f
                    if f.stage == 11:
                        print("D 组已完成，正在导出数据，请等待输出目录提示。", flush=True)
                        return True
                # 按行显示每次状态上报，允许 UTF-8 字符跨串口分包。
                stream = tail + chunk
                end = 0
                for match in STATUS_LINE.finditer(stream):
                    end = match.end()
                    print(match[0].decode("utf-8", errors="replace").rstrip(), flush=True)
                    warned = True  # 文本调试或失能锁定时不会继续收到 GS01。
                tail = stream[end:][-512:]
        except KeyboardInterrupt:
            print("停止接收。采集端只读，停机请使用遥控器。")
            return prev is not None


def ratio(beta):
    """与 gas_spring.cc 的几何项一致，独立于固定推力参数。"""
    a, b, ls, lm = .21, .25, .051, .04937
    theta, alpha = .827635131, .121823982
    u = beta + alpha
    dx = a - lm*math.cos(u) - ls*math.cos(theta)
    dy = lm*math.sin(u) - ls*math.sin(theta)
    lc = math.hypot(dx, dy)
    length = math.sqrt(a*a + b*b - 2*a*b*math.cos(beta))
    if not 0 < beta < math.pi or math.sin(beta) < 1e-4 or not lc:
        return math.nan, lc
    return lm*length*(dx*math.sin(u) + dy*math.cos(u))/(a*b*lc*math.sin(beta)), lc


def reject(f, gap):
    if f.stage not in (4, 5):
        return STAGES[f.stage]
    if gap:
        return "断帧"
    if f.limited:
        return "限幅"
    if not all(map(math.isfinite, f[11:])):
        return "非有限值"
    if max((f.ms - t) % 2**32 for t in (f.small_ms, f.big_ms)) > 10:
        return "反馈过期"
    if abs(f.small_ms - f.big_ms) > 2:
        return "反馈不同步"
    if abs(f.ref_speed) < .0199 or abs(f.speed - f.ref_speed) > .008:
        return "换向或速度偏差"
    # 固件以 float32 发送长度，保留端点的浮点舍入误差。
    if not LEN_MIN_MM - 1e-4 <= f.length * 1000 <= LEN_MAX_MM + 1e-4:
        return "行程外"
    if f.group % 2 and abs(math.remainder(f.phi + math.pi, 2*math.pi)) > .055:
        return "角度偏差"
    return ""


def unpack(path):
    frames, buf, prev, boot = [], bytearray(), None, 1
    with path.open("rb") as src:
        while chunk := src.read(65536):
            buf.extend(chunk)
            for f in decode(buf):
                if prev and f.seq < prev.seq:
                    boot += 1
                    prev = None
                gap = (f.seq - prev.seq - 1) if prev else 0
                frames.append((boot, f, gap, reject(f, gap)))
                prev = f
    if not frames:
        raise SystemExit("没有可校验的 GS01 数据帧，请检查串口、波特率和固件。")
    return frames


def phi_deg(phi):
    return 180 + math.degrees(math.remainder(phi - math.pi, 2*math.pi)) - 360


def paired(rows):
    """按尝试号隔离数据。只有正常完成且捕获准备、伸收和结束标记的组进入配对。"""
    stages, bins, cycles = defaultdict(set), defaultdict(list), defaultdict(set)
    for boot, f, gap, reason in rows:
        key = boot, f.group, f.attempt
        stages[key].add(f.stage)
        if f.stage in (4, 5):
            cycles[key].add(f.cycle)
        if not reason:
            mm = 5 * round(f.length * 200)
            bins[key, f.cycle, mm, f.stage].append(f)
    complete = {k for k, states in stages.items() if {1, 3, 4, 5, 8} <= states
                and states.intersection({9, 11}) and 10 not in states}
    result = []
    for key in sorted(complete):
        boot, group, attempt = key
        for cycle in sorted(cycles[key]):
            for mm in range(LEN_MIN_MM, LEN_MAX_MM + 1, 5):
                a, b = (bins[key, cycle, mm, d] for d in (4, 5))
                record = dict(boot=boot, group=group, attempt=attempt, cycle=cycle, mm=mm,
                              n_out=len(a), n_in=len(b), reason="")
                result.append(record)
                if min(len(a), len(b)) < 5:
                    record["reason"] = "有效双向样本不足"
                    continue
                def center(name, convert=float):
                    return [median(convert(getattr(f, name)) for f in batch) for batch in (a, b)]
                beta = center("beta")
                phi = center("phi", phi_deg)
                v = center("speed")
                if (abs(beta[0]-beta[1]) > .015 or abs(math.remainder(phi[0]-phi[1], 360)) > 3
                        or abs(v[0]+v[1]) > .005):
                    record["reason"] = "伸收姿态或速度不匹配"
                    continue
                beta = sum(beta)/2
                k, lc = ratio(beta)
                if not math.isfinite(k) or k < .05:
                    record["reason"] = "几何奇异"
                    continue
                f_out, f_in = center("fb_force")
                fl = -(f_out + f_in)/2
                record.update(first_out=a[0].seq, last_out=a[-1].seq,
                              first_in=b[0].seq, last_in=b[-1].seq,
                              length_m=sum(center("length"))/2, beta_rad=beta,
                              phi_deg=phi[0]+math.remainder(phi[1]-phi[0], 360)/2,
                              lc_mm=lc*1000, K=k, out_N=f_out, in_N=f_in,
                              resistance_N=(f_out-f_in)/2, FL_N=fl,
                              cmd_FL_N=-sum(center("cmd_force"))/2,
                              Fc_N=fl/k, theory_N=350*k, error_N=fl-350*k)
    return complete, result


def summarize(pairs):
    """一轮作为独立验证，推力拟合不跨腿侧、模式或重启合并。"""
    import numpy as np
    groups = defaultdict(list)
    for row in pairs:
        if not row["reason"]:
            groups[row["boot"], row["group"], row["attempt"]].append(row)
    summary, fits = [], []
    for (boot, group, attempt), data in sorted(groups.items()):
        base = dict(boot=boot, group=group, attempt=attempt)
        bins = defaultdict(list)
        for row in data:
            bins[row["mm"]].append(row)
        for mm, batch in sorted(bins.items()):
            r = dict(base, mm=mm, rounds=len(batch))
            for name in ("length_m", "beta_rad", "phi_deg", "lc_mm", "K", "FL_N", "Fc_N", "error_N"):
                r[name] = median(item[name] for item in batch)
            for name in ("FL_N", "Fc_N"):
                vals = [item[name] for item in batch]
                r[name+"_min"], r[name+"_max"] = min(vals), max(vals)
            summary.append(r)
        matched = [batch for batch in bins.values() if len(batch) >= 3]
        if len(matched) < 6:
            fits.append(dict(base, trend="不足 3 轮或共同位置不足 6 个"))
            continue
        matched.sort(key=lambda batch: batch[0]["mm"])
        data = [row for batch in matched for row in batch]
        last = max(row["cycle"] for row in data)
        train = [r for r in data if r["cycle"] != last]
        valid = [r for r in data if r["cycle"] == last]
        def col(batch, field):
            return np.array([r[field] for r in batch])
        x, y = col(train, "beta_rad"), col(train, "Fc_N")
        z, k, actual = col(valid, "beta_rad"), col(valid, "K"), col(valid, "FL_N")
        delta = []
        width = max(2, len(matched)//5)
        for cycle in sorted({r["cycle"] for r in data}):
            ends = [[r["Fc_N"] for batch in edge for r in batch if r["cycle"] == cycle]
                    for edge in (matched[:width], matched[-width:])]
            if all(ends):
                delta.append(median(ends[0])-median(ends[1]))
        spread = median(float(np.ptp(col(batch, "Fc_N"))) for batch in matched)
        trend = "不明确"
        if len(delta) >= 3:
            if min(delta) > spread:
                trend = "压缩时上升"
            elif max(delta) < -spread:
                trend = "压缩时下降"
        degrees = [0, 1, 2] if trend != "不明确" else [0]
        # 训练轮内交叉验证选阶，保留最后一轮只评估一次。
        def score(degree):
            errors = []
            for i in sorted({r["cycle"] for r in train}):
                mask = col(train, "cycle") != i
                coeff = np.polynomial.polynomial.polyfit(x[mask], y[mask], degree)
                errors.extend(np.abs(np.polynomial.polynomial.polyval(x[~mask], coeff)-y[~mask]))
            return np.mean(errors)
        # 验证误差相差不足 0.1 N 时保留较低阶模型，避免把数值噪声拟合成曲率。
        scores = [score(degree) for degree in degrees]
        d = next(i for i, error in enumerate(scores) if error <= min(scores) + .1)
        c = np.polynomial.polynomial.polyfit(x, y, d)
        err = abs(k*np.polynomial.polynomial.polyval(z, c)-actual)
        fits.append(dict(base, trend=trend, delta_N=median(delta) if delta else None,
                         spread_N=spread, degree=d, a0=c[0], a1=c[1] if d>0 else 0,
                         a2=c[2] if d>1 else 0, min_rad=x.min(), max_rad=x.max(),
                         validation_round=last, MAE_N=err.mean(), max_error_N=err.max(),
                         baseline_MAE_N=np.mean(abs(350*k-actual))))
    return summary, fits


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--port", help="USART1 串口，例如 /dev/ttyACM0")
    source.add_argument("--input", type=Path, help="已有 .bin 文件")
    parser.add_argument("--out", type=Path, default=None)
    parser.add_argument("--simulated", action="store_true", help="给模拟报告加标记")
    args = parser.parse_args()
    folder = args.out or Path(time.strftime("gas_%Y%m%d_%H%M%S"))
    folder.mkdir(parents=True, exist_ok=False)
    path = args.input or folder / "capture.bin"
    if args.port:
        print(f"接收目录 {folder.resolve()}", flush=True)
        if not collect(args.port, path):
            log = path.with_name("status.log")
            path.rename(log)
            print(f"串口日志 {log.resolve()}")
            return
    rows = unpack(path)
    complete, pairs = paired(rows)
    from report import export
    summary, fits = summarize(pairs)
    export(folder, rows, complete, pairs, summary, fits, args.simulated or path.name.startswith("simulated"))
    print(f"收到 {len(rows)} 帧，累计丢帧 {sum(r[2] for r in rows)}，完整组 {len(complete)}，"
          f"有效配对 {sum(not r['reason'] for r in pairs)}。输出 {folder.resolve()}")
    if not complete or not summary:
        raise SystemExit("无完整有效组，仅保留诊断数据。")


if __name__ == "__main__":
    main()
