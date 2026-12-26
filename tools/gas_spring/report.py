"""将原始样本、配对依据和独立验证结果放在同一个工作簿中。"""
import csv
from collections import deque
import math
from collections import defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import MaxNLocator
from matplotlib import font_manager
import xlsxwriter

from sample import GROUPS, STAGES, FAULTS, FIELDS, LEN_MIN_MM, LEN_MAX_MM

NAVY, TEAL, ORANGE = "#142E48", "#007E79", "#C95721"


def plots(folder, summary, demo):
    fonts = {f.name for f in font_manager.fontManager.ttflist}
    for font in ("Noto Sans CJK JP", "Noto Sans CJK SC", "Microsoft YaHei", "PingFang SC", "SimHei"):
        if font in fonts:
            plt.rcParams["font.family"] = font
            break
    plt.rcParams.update({"axes.unicode_minus": False, "text.color": NAVY, "axes.labelcolor": NAVY,
                         "xtick.color": NAVY, "ytick.color": NAVY, "font.size": 10})
    data = defaultdict(list)
    for row in summary:
        data[row["boot"], row["group"], row["attempt"]].append(row)
    files = []
    for index, (title, x, y, xlabel, ylabel) in enumerate([
        ("虚拟腿长与腿部推力", "length_m", "FL_N", "实测腿长 (mm)", "轴向推力 F_L (N)"),
        ("腿摆角与腿部推力", "phi_deg", "FL_N", "实际摆角 φ (°)", "轴向推力 F_L (N)"),
        ("膝角与气弹簧推力", "beta_rad", "Fc_N", "膝内角 β (°)", "等效推力 Fc (N)")
    ]):
        fig, axes = plt.subplots(1, 2, figsize=(13.6, 5.7))
        fig.subplots_adjust(top=.77, bottom=.18, wspace=.26, left=.075, right=.95)
        fig.text(.035, .91, f"{index+1:02d}    {title}", fontsize=19, weight="bold")
        fig.text(.96, .91, "模拟数据 · 非实测" if demo else "RM27 WBR   /   采样分析",
                 ha="right", color=ORANGE if demo else TEAL, fontsize=13)
        fig.text(.036, .84, "每个点为多轮中位数。颜色表示实测腿长，固定组按 −180° 附近展开。"
                 if index == 1 else "点为多轮中位数，阴影为最小至最大值。两组的接地条件不同，分开解读。", fontsize=11)
        for side, ax in enumerate(axes):
            ax.set_title(("左腿", "右腿")[side], loc="left", pad=9)
            ax.grid(axis="y", color="#DFE7EA")
            ax.set_axisbelow(True)
            ax.set(xlabel=xlabel, ylabel=ylabel)
            ax.spines[["top", "right"]].set_visible(False)
            ax.spines[["left", "bottom"]].set_color("#ACC0CC")
            ax.xaxis.set_major_locator(MaxNLocator(nbins=6))
            ax.ticklabel_format(useOffset=False, style="plain")
            if index == 2:
                ax.axhline(350, color="#718291", ls="--", lw=1.2, label="350 N 参考")
            found = False
            for (boot, group, attempt), batch in data.items():
                if side != group // 2:
                    continue
                found = True
                label = GROUPS[group] + f" · {boot}/{attempt}"
                color = TEAL if group % 2 else ORANGE
                xx = [r[x] * (1000 if index==0 else 180/math.pi if index==2 else 1) for r in batch]
                yy = [r[y] for r in batch]
                if index == 1:
                    points = ax.scatter(xx, yy, c=[r["length_m"]*1000 for r in batch],
                                        s=38, marker="s" if group%2 else "o", label=label,
                                        cmap="viridis", vmin=LEN_MIN_MM, vmax=LEN_MAX_MM,
                                        edgecolors="white", linewidths=.45)
                else:
                    # 不将中间缺少配对数据的区间连成曲线。
                    start = 0
                    for i in range(1, len(batch)+1):
                        if i != len(batch) and batch[i]["mm"] == batch[i-1]["mm"] + 5:
                            continue
                        ax.plot(xx[start:i], yy[start:i], "o-", color=color, ms=3.3, lw=1.6,
                                label=label if start==0 else None)
                        ax.fill_between(xx[start:i], [r[y+"_min"] for r in batch[start:i]],
                                        [r[y+"_max"] for r in batch[start:i]], color=color, alpha=.17)
                        start = i
            if found:
                ax.legend(loc="best", fontsize=8, framealpha=.85)
            else:
                ax.text(.5,.5,"无有效配对",transform=ax.transAxes,ha="center")
        if index == 1:
            fig.colorbar(points, ax=axes, label="腿长 (mm)", fraction=.035, pad=.035)
        image = folder / ("length.png", "angle.png", "spring.png")[index]
        fig.savefig(image, dpi=150, facecolor="white")
        plt.close(fig)
        files.append(image)
    return files


def export(folder, rows, complete, pairs, summary, fits, demo):
    images = plots(folder, summary, demo) if summary else []
    book = xlsxwriter.Workbook(str(folder/"gas_spring.xlsx"), {"constant_memory": True})
    title = book.add_format({"font_size": 16, "bold": True, "font_color": "white",
                             "bg_color": NAVY, "valign": "vcenter", "indent": 1})
    head = book.add_format({"bold": True, "font_color": "white", "bg_color": TEAL, "valign":"vcenter"})
    number = book.add_format({"num_format": "0.000000"})
    note = book.add_format({"font_color": NAVY, "valign":"vcenter", "indent":1})
    label = "模拟数据 · 非实测   /   " if demo else ""
    front = book.add_worksheet("实验概览")
    front.hide_gridlines(2)
    front.set_column(0, 12, 12)
    front.set_row(0, 36)
    front.merge_range(0,0,0,12,label+"轮腿气弹簧   /   推力趋势与数据完整性", title)
    stats = [f"串口有效帧 {len(rows):,}    ·    序号缺帧 {sum(r[2] for r in rows):,}    ·    完整尝试 {len(complete)}    ·    有效配对 {sum(not r['reason'] for r in pairs)}",
             "组号 0 / 1 / 2 / 3 对应 A 左自由接地、B 左固定离地、C 右自由接地、D 右固定离地。图例末尾为上电批次 / 尝试编号。",
             "优先看固定离地组。地面载荷、连杆自重和电机力矩偏差会影响结果。缺失或中断的区间不插值。",
             "拟合表达式 Fc = a0 + a1 β + a2 β²，β 用 rad。MAE 为末轮验证的腿推力平均绝对误差，单位 N。",
             "原始数据采用 m、rad、s、N、N·m，时间戳单位 ms。力矩已转为模型方向，伸腿为正。"]
    for i, text in enumerate(stats,1):
        front.set_row(i,24)
        front.merge_range(i,0,i,12,text,note)
    for i, path in enumerate(images):
        front.insert_image(7+i*24, 0, str(path), {"x_scale":.78, "y_scale":.78})

    def table(name, columns, records, raw=False):
        sheet = book.add_worksheet(name)
        sheet.freeze_panes(2,3)
        sheet.set_row(0,30)
        sheet.merge_range(0,0,0,len(columns)-1,label+name,title)
        sheet.set_row(1,24)
        sheet.write_row(1,0,columns,head)
        for j, key in enumerate(columns):
            sheet.set_column(j, j, 30 if key in ("reason","trend","fault_name") else max(14,len(key)+4))
        n = 1
        with (folder/(name+".csv")).open("w", newline="", encoding="utf-8-sig") as out:
            writer = csv.writer(out)
            writer.writerow(columns)
            for n, record in enumerate(records,2):
                values = record if raw else [record.get(key) for key in columns]
                writer.writerow(values)
                for j, value in enumerate(values):
                    if isinstance(value, float):
                        if math.isfinite(value):
                            sheet.write_number(n,j,value,number)
                    else:
                        sheet.write(n,j,value)
        if n>1:
            sheet.autofilter(1,0,n,len(columns)-1)

    for name, records in (("趋势拟合",fits),("分组统计",summary),("伸收配对",pairs)):
        if records:
            table(name,list(dict.fromkeys(k for r in records for k in r)),records)

    def raw_rows():
        # 反馈先读、指令后发。在记录帧中找两个反馈时间之前最近的指令，仅供诊断。
        recent = deque(maxlen=4)
        prev_key = None
        for boot, f, gap, reason in rows:
            key = (boot, f.group, f.attempt)
            if key != prev_key or gap:
                recent.clear()
            prev_key = key
            ref = next((r for r in reversed(recent)
                        if 0 < min(f.small_ms, f.big_ms) - r.cmd_ms <= 10), None)
            recent.append(f)
            lag = f.ms - ref.cmd_ms if ref else None
            delta = f.fb_force - ref.cmd_force if ref else None
            angle_err = math.remainder(f.ref_phi - f.phi, 2*math.pi) if math.isfinite(f.phi) else None
            yield [boot, GROUPS[f.group], STAGES[f.stage], FAULTS[f.fault], gap, int(key in complete),
                   reason or ("" if key in complete else "本组未完整结束"), *f,
                   angle_err, ref.seq if ref else None, lag, delta]
    table("原始采样", ["boot", "test", "phase", "fault_name", "lost", "complete", "reason"] +
          FIELDS + ["phi_err_rad", "prior_seq", "prior_age_ms", "fb_minus_prior_N"], raw_rows(), raw=True)
    book.close()
