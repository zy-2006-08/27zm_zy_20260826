#!/usr/bin/env python3
"""日志摘要: 把一份几万行的日志压成一屏中文摘要。

只读日志, 原文件一个字不改, 照样可以整份丢给 AI 分析。

VS Code 里不用敲命令:
  * 看最新一次: 顶上菜单「终端」->「运行任务...」-> 选「看最新日志摘要」
  * 看某一份:   在左边文件列表里打开 build/logs 下的那个 .log, 按 Alt+N
  两种都会在编辑器里打开 build/日志摘要.txt。
命令行: python3 devTools/log_summary.py [日志文件] [--open]
  不给文件 = build/logs 里最新的一份; --open = 另存成 build/日志摘要.txt 并在 VS Code 里打开

统计部分在同目录的 log_stats.py。只用标准库, 兼容 Python 3.8 (Jetson 小电脑上的 Python 可能比较旧)。
"""
from __future__ import annotations

import shutil
import subprocess
import sys
import unicodedata
from datetime import timedelta
from pathlib import Path
from typing import Callable

sys.dont_write_bytecode = True  # 不在 devTools/ 下生成 __pycache__
from log_stats import Avg, Report, Window, read_log  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
LOG_DIR = ROOT / "build" / "logs"
SUMMARY_FILE = ROOT / "build" / "日志摘要.txt"
STEPS = (10, 15, 20, 30, 60, 120, 300, 600)  # 时间表每行几秒: 挑最小的、让表不超过 20 行的那个


def width(s: str) -> int:
    """终端里的显示宽度: 汉字占两格。"""
    return sum(2 if unicodedata.east_asian_width(c) in "WF" else 1 for c in s)


def pad(s: str, n: int) -> str:
    return s + " " * max(0, n - width(s))


def cut(s: str, n: int) -> str:
    """超过 n 格就截断, 免得一行折成好几行。"""
    out = ""
    for c in s:
        if width(out + c) > n:
            return out + "…"
        out += c
    return out


def pct(a: int, b: int) -> str:
    return f"{100 * a / b:.0f}%" if b else "-"


def frame_ratio(hit: int, total: int) -> str:
    return f"{hit}/{total} 帧（{pct(hit, total)}）" if total else "-"


def num(x: float | None) -> str:
    return "-" if x is None else f"{x:.1f}"


def mean_and_peak(r: Report, total: Window, pick: Callable[[Window], Avg], unit: str) -> str:
    """平均值, 加上按 1 秒平均后的最大值。"""
    peaks = [m for m in (pick(w).mean() for w in r.seconds.values()) if m is not None]
    if not peaks:
        return "-"
    return f"平均 {num(pick(total).mean())} {unit}，最高 {max(peaks):.1f} {unit}（按 1 秒平均）"


def first_check(r: Report, total: Window) -> str:
    """只给有证据的排查入口，不把缺少日志当成零，也不猜参数。"""
    if r.first_error:
        return f"先查第一条错误：{cut(r.first_error, 110)}"
    if r.write_error:
        return f"先查通信：主机串口写入失败。原日志：{cut(r.write_error, 110)}"
    incomplete = total.short_writes + total.zero_bytes + total.exceptions
    if incomplete:
        return f"先查通信：主机有 {incomplete} 次写入异常或不完整。按下方时间表查同一时段的串口错误，先别调跟随。"
    if r.dropped:
        return f"先查对时：日志记录丢弃 {r.dropped} 帧。对照同一时段的帧映射、姿态可用性和时间戳，不能直接判为相机故障。"
    if r.pitch_clamps:
        return f"先查行程：记录到 {r.pitch_clamps} 次俯仰限幅。核对坐标方向、零点和机械范围，不要放宽限位。"
    if not total.obs_total or total.filtered_total != total.obs_total:
        return "观测统计不齐：请用单次运行中包含完整 [观测] 周期的新日志。旧日志或缺记录不能当成零。"
    if not total.det_hit:
        return "先查图像和检测：这些周期里没有候选框。先核对原图中是否有可见目标，暂时判断不了跟随。"
    if not total.filtered_hit:
        return "先查筛选：有候选框，筛选后全空。对照同一段的类别、颜色与模式记录。"
    if not total.solved:
        return "先查位置解算：筛后有候选，但没记录到有效位置。先分清未匹配和解算失败，不能据此判定标定错误。"
    return "记录中有成功解算，但不足以判断跟随好坏。先对齐同一时刻的请求和独立反馈，不凭汇总数字改参数。"


def overview(r: Report, total: Window) -> list[str]:
    """【整体】每项一行。"""
    run = r.duration() - r.main_start if r.main_start is not None else 0.0
    filtered = frame_ratio(total.filtered_hit, total.filtered_total)
    if total.filtered_total:
        filtered += f"；最低 2 秒 {r.filtered_min}%，低于 50% 的 2 秒有 {r.filtered_low} 次"
    sent = writes = "-"
    if total.sent:
        sent = (f"尝试写 {total.sent} 帧，mode!=0 占 {pct(total.sent_on, total.sent)}；"
                f"mode 全为 0 的周期有 {r.sent_zero} 次")
        known = total.host_full + total.short_writes + total.zero_bytes + total.exceptions
        writes = (f"完整写入 {total.host_full}，非零短写 {total.short_writes}，零字节 {total.zero_bytes}，"
                  f"异常 {total.exceptions}") if known else ""
        if known < total.sent:
            writes += ("，" if known else "") + f"结果未知 {total.sent - known} 帧（旧日志或统计不全）"
        writes += "；是否超时、电控是否接收或采用均未知"
    fire = (f"CMD 请求上升沿记录 {total.fires} 条，SHOT 计数字段增加记录 {r.shots} 条（均非实际发数）。"
            "当前电控源码将计数固定为 0，缺少 SHOT 不代表 0 发。")
    rows = [
        ("处理帧率", f"平均 {total.frames / run:.0f} 帧/秒" if total.frames and run > 0 else "-"),
        ("观测口径", "分母为进入检测的已对齐处理帧；非空比例不是准确率，旧日志只计筛后非空"),
        ("检测非空", frame_ratio(total.det_hit, total.obs_total)),
        ("筛后非空", filtered),
        ("解算成功", frame_ratio(total.solved, total.obs_total)),
        ("对时丢弃", f"{r.dropped} 帧（仅汇总周期）" if r.dropped is not None else "未记录"),
        ("观测拟合", (f"有目标调用 {r.fit_inputs}，执行 {r.fit_solved}，通过 {r.fit_valid}，写入副本 {r.fit_used}。"
                    "按规划调用计，不是图像帧数；写入可能含之前的平滑量，不代表效果变好。")
                   if r.fit_inputs is not None else "未记录"),
        ("角点精修", pct(r.refine_ok, r.refine_total) + (" 成功" if r.refine_total else "")),
        ("云台指令", sent),
        ("主机写入", writes),
        ("指令模式切换", f"{r.mode_switches} 条"),
        ("FIREPROBE", fire),
        ("处理间隔过长", f"{total.lags} 次（相邻跟踪处理帧时间戳相差超过 0.1 秒）"),
        ("pitch 限幅", f"{r.pitch_clamps} 次（视觉要的角度超出机械行程时会被限幅）"),
        ("PnP 单板距离", mean_and_peak(r, total, lambda w: w.dist, "米")),
        ("EKF 估计转速", mean_and_peak(r, total, lambda w: w.vyaw, "rad/s")),
        ("EKF 估计车速", mean_and_peak(r, total, lambda w: w.speed, "m/s")),
    ]
    return [f"  {pad(k, 14)}{v}" for k, v in rows]


def hints(w: Window, span: float) -> str:
    """一段时间里值得注意的情况。"""
    out = []
    if w.filtered_total and w.filtered_hit < 0.5 * w.filtered_total:
        out.append("筛后非空比例低")
    elif w.filtered_total and w.sent and w.sent_on < 0.2 * w.sent:
        out.append("筛后非空比例高但控制请求少")
    if w.short_writes or w.zero_bytes or w.exceptions:
        out.append("主机写入异常或不完整")
    if w.frames and w.frames < 40 * span:
        out.append("处理帧率低")
    if w.lags:
        out.append(f"处理间隔过长 {w.lags} 次")
    return "、".join(out)


def timeline(r: Report) -> list[str]:
    """【按时间看】每段一行, 一眼看出哪一段出了问题。"""
    dur = int(r.duration()) + 1
    step = next((s for s in STEPS if dur / s <= 20), STEPS[-1])
    cols = [("开始", 10), ("处理帧率", 10), ("检测非空", 10), ("筛后非空", 10), ("解算成功", 10),
            ("mode!=0", 9), ("CMD上升沿", 11), ("PnP距离m", 10), ("EKF转速", 9), ("EKF车速", 9)]
    lines = [f"【按时间看】（每 {step} 秒一行；PnP 单板距离，EKF 估计转速 rad/s、车速 m/s）",
             "  " + "".join(pad(name, n) for name, n in cols) + "提示"]
    assert r.first is not None
    for start in range(0, dur, step):
        w = Window()
        for s in range(start, min(start + step, dur)):
            w.merge(r.seconds.get(s, Window()))
        if not (w.frames or w.filtered_total or w.sent or w.dist.n or w.vyaw.n or w.speed.n or w.fires or w.lags):
            continue
        span = min(step, dur - start)
        cells = [
            (r.first + timedelta(seconds=start)).strftime("%H:%M:%S"),
            f"{w.frames / span:.0f}" if w.frames else "-",
            pct(w.det_hit, w.obs_total),
            pct(w.filtered_hit, w.filtered_total),
            pct(w.solved, w.obs_total),
            pct(w.sent_on, w.sent),
            str(w.fires),
            num(w.dist.mean()),
            num(w.vyaw.mean()),
            num(w.speed.mean()),
        ]
        lines.append("  " + "".join(pad(c, n) for c, (_, n) in zip(cells, cols)) + hints(w, span))
    return lines if len(lines) > 2 else [*lines, "  （没有可列入时间表的记录）"]


def notes(r: Report) -> list[str]:
    """启动阶段的提示、运行中的警告、最后几行。"""
    out: list[str] = []
    if r.main_start is None:
        out += ["", "未找到处理帧率记录，无法计算平均处理帧率。"]
    if r.startup:
        out += ["", "【启动阶段的提示】（处理第一帧之前）"] + [f"  {cut(s, 110)}" for s in r.startup[:12]]
        out += [f"  ……还有 {len(r.startup) - 12} 条"] if len(r.startup) > 12 else []
    if r.warnings:
        out += ["", "【运行中的警告和错误】（同一种合并计数，具体数字换成了 N）"]
        out += [f"  {n:>6} 次  {cut(s, 100)}" for s, n in r.warnings.most_common(10)]
    out += ["", "【最后 5 行】（看程序是怎么结束的）"] + [f"  {cut(s, 110)}" for s in r.tail]
    return out


def render(r: Report, path: Path) -> list[str]:
    """拼出整份摘要。"""
    total = Window()
    for w in r.seconds.values():
        total.merge(w)
    dur = r.duration()
    assert r.first is not None and r.last is not None
    try:
        shown = path.resolve().relative_to(ROOT)
    except ValueError:
        shown = path
    head = [
        "=" * 64,
        f"日志摘要  {path.name}",
        f"时间  {r.first:%Y-%m-%d %H:%M:%S} 到 {r.last:%H:%M:%S}，共 {int(dur // 60)} 分 {int(dur % 60)} 秒",
        "=" * 64,
        "",
        "【先查这一项】（排查顺序，不是故障定论）",
        "  " + first_check(r, total),
        "",
        "【整体】",
    ]
    tail = [
        "",
        f"原始日志（要给 AI 分析就用这份）: {shown}",
        "下次看最新一次: 顶上菜单「终端」→「运行任务...」→「看最新日志摘要」；看某一份: 打开那个 .log 按 Alt+N",
    ]
    return head + overview(r, total) + [""] + timeline(r) + notes(r) + tail


def pick_log(argv: list[str]) -> Path:
    """有参数就用参数给的文件; 没有就挑 build/logs 里最新的一份(按修改时间)。"""
    if argv:
        p = Path(argv[0])
        return p if p.exists() or p.is_absolute() else ROOT / p
    logs = sorted(LOG_DIR.glob("[0-9][0-9][0-9][0-9]-*.log"), key=lambda p: p.stat().st_mtime)
    if not logs:
        sys.exit(f"{LOG_DIR} 里还没有日志, 先跑一次程序。")
    return logs[-1]


def open_in_editor(text: str) -> None:
    """把摘要存成 build/日志摘要.txt, 再用 VS Code 的 code 命令在编辑器里打开它。"""
    SUMMARY_FILE.write_text(text + "\n", encoding="utf-8")
    code = shutil.which("code")
    try:
        opened = code is not None and subprocess.run([code, "-r", str(SUMMARY_FILE)], timeout=10).returncode == 0
    except subprocess.TimeoutExpired:
        opened = False
    where = "已经在编辑器里打开" if opened else "在左边文件列表的 build 文件夹里，双击打开"
    print(f"\n摘要也存成了 build/{SUMMARY_FILE.name}，{where}。")


def main(argv: list[str]) -> int:
    """选日志 -> 读 -> 打印摘要; 带 --open 时再存成文件并在编辑器里打开。"""
    path = pick_log([a for a in argv if a != "--open"])
    try:
        report = read_log(path)
    except FileNotFoundError:
        print(f"找不到日志文件: {path}")
        return 1
    if report.first is None:
        print(f"{path} 里没有带时间的日志行, 可能不是程序日志。")
        return 1
    text = "\n".join(render(report, path))
    print(text)
    if "--open" in argv:
        open_in_editor(text)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
