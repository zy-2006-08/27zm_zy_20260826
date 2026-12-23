"""读一份日志, 按秒统计处理帧、观测、云台指令、请求、距离、转速和警告。

给 log_summary.py 用, 自己不单独运行。只用标准库, 兼容 Python 3.8。
"""
from __future__ import annotations

import re
from collections import Counter, deque
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path

ANSI = re.compile(r"\x1b\[[0-9;]*m")  # 终端颜色码, screen 录下来的 aim_screen.log 里有
HEAD = re.compile(r"^\[(\d{4}-\d\d-\d\d \d\d:\d\d:\d\d\.\d+)\] \[(\w+)\] (.*)")
FRAME = re.compile(r"^(fps::|\[\d+\] yolo: )")  # 兼容旧日志中的 [帧号] yolo:
OBS = re.compile(r"\[观测\] 近2秒 (\d+) 帧, 检测非空 (\d+) 帧, 筛后非空 (\d+) 帧, 解算成功 (\d+) 帧")
FIT = re.compile(r"\[观测拟合\] 有目标调用 (\d+), 执行 (\d+), 通过 (\d+), 写入副本 (\d+)")
DROP = re.compile(r"(?:对齐失败，丢弃|期间丢弃) (\d+) 帧")
LEGACY = re.compile(r"\[识别率\] 近2秒 (\d+) 帧, 有目标 (\d+) 帧")
REFINE = re.compile(r"角点精修 (\d+)/(\d+) 成功")
SENT = re.compile(r"\[Gimbal\] (?:近2秒发出|本周期尝试写) (\d+) 帧")
SENT_ON = re.compile(r"\((\d+) 帧\)")
WRITES = re.compile(r"主机完整写入 (\d+), 非零短写 (\d+), 零字节 (\d+), 异常 (\d+)\b")
DIST = re.compile(r" d=([-\d.]+)")
VYAW = re.compile(r" vyaw=([-\d.]+)")
SPEED = re.compile(r" v=([-\d.]+)")
NUMBER = re.compile(r"(^|[^A-Za-z_])-?\d+(\.\d+)?")
LEVELS = {"warning": "警告", "error": "错误", "critical": "严重"}
PERIODIC = ("[观测]", "[识别率]", "[Gimbal] 近2秒", "[Gimbal] 本周期尝试写")  # 周期汇总单独统计, 不算进警告


@dataclass
class Avg:
    """平均值累加器。逐个往里加数, 所以是可变的。"""

    total: float = 0.0
    n: int = 0

    def add(self, x: float) -> None:
        self.total += x
        self.n += 1

    def merge(self, other: Avg) -> None:
        self.total += other.total
        self.n += other.n

    def mean(self) -> float | None:
        return self.total / self.n if self.n else None


@dataclass
class Window:
    """一段时间里的累计量。先按 1 秒一格记, 输出时再合并成更长的段, 所以是可变的。"""

    frames: int = 0
    obs_total: int = 0  # 只有新日志有检测非空和解算成功两项
    det_hit: int = 0
    solved: int = 0
    filtered_total: int = 0
    filtered_hit: int = 0
    sent: int = 0  # 新旧日志都只算尝试，旧日志没有主机写结果
    sent_on: int = 0
    host_full: int = 0
    short_writes: int = 0
    zero_bytes: int = 0
    exceptions: int = 0
    fires: int = 0
    lags: int = 0
    dist: Avg = field(default_factory=Avg)
    vyaw: Avg = field(default_factory=Avg)
    speed: Avg = field(default_factory=Avg)

    def merge(self, o: Window) -> None:
        self.frames += o.frames
        self.obs_total += o.obs_total
        self.det_hit += o.det_hit
        self.solved += o.solved
        self.filtered_total += o.filtered_total
        self.filtered_hit += o.filtered_hit
        self.sent += o.sent
        self.sent_on += o.sent_on
        self.host_full += o.host_full
        self.short_writes += o.short_writes
        self.zero_bytes += o.zero_bytes
        self.exceptions += o.exceptions
        self.fires += o.fires
        self.lags += o.lags
        self.dist.merge(o.dist)
        self.vyaw.merge(o.vyaw)
        self.speed.merge(o.speed)


@dataclass
class Report:
    """整份日志的累计结果。读日志时逐行往里加, 所以是可变的。"""

    first: datetime | None = None
    last: datetime | None = None
    main_start: float | None = None  # 处理第一帧的时刻(秒), 在这之前算启动阶段
    seconds: dict[int, Window] = field(default_factory=dict)
    filtered_min: int = 100
    filtered_low: int = 0
    refine_ok: int = 0
    refine_total: int = 0
    sent_zero: int = 0
    mode_switches: int = 0
    shots: int = 0
    pitch_clamps: int = 0
    first_error: str = ""
    write_error: str = ""
    dropped: int | None = None
    fit_inputs: int | None = None
    fit_solved: int = 0
    fit_valid: int = 0
    fit_used: int = 0
    warnings: Counter[str] = field(default_factory=Counter)
    startup: list[str] = field(default_factory=list)
    tail: deque[str] = field(default_factory=lambda: deque(maxlen=5))

    def duration(self) -> float:
        return (self.last - self.first).total_seconds() if self.first and self.last else 0.0


def add_abs(avg: Avg, pattern: re.Pattern[str], msg: str) -> None:
    """从 msg 里找 pattern 的数, 取绝对值加进 avg。"""
    m = pattern.search(msg)
    if m:
        avg.add(abs(float(m.group(1))))


def add_periodic(r: Report, w: Window, msg: str) -> None:
    """处理每 2 秒一条的汇总行: 观测、角点精修、云台指令。"""
    if "近2秒" not in msg and not msg.startswith("[Gimbal] 本周期尝试写"):
        return
    obs, legacy = OBS.match(msg), LEGACY.match(msg)
    if obs or legacy:
        if obs:
            total, detected, hit, solved = map(int, obs.groups())
            if not 0 <= solved <= hit <= detected <= total:
                return
            w.obs_total += total
            w.det_hit += detected
            w.solved += solved
        else:
            total, hit = map(int, legacy.groups())
        if not total or hit > total:
            return
        w.filtered_total += total
        w.filtered_hit += hit
        pct = 100 * hit // total
        r.filtered_min = min(r.filtered_min, pct)
        r.filtered_low += pct < 50
    elif refine := REFINE.search(msg):
        r.refine_ok += int(refine.group(1))
        r.refine_total += int(refine.group(2))
    elif sent := SENT.search(msg):
        attempts = int(sent.group(1))
        w.sent += attempts
        on = SENT_ON.search(msg)
        controls = int(on.group(1)) if on else 0
        w.sent_on += controls
        r.sent_zero += controls == 0
        results = WRITES.search(msg)
        if results:
            full, short, zero, errors = map(int, results.groups())
            if full + short + zero + errors == attempts:
                w.host_full += full
                w.short_writes += short
                w.zero_bytes += zero
                w.exceptions += errors


def add_line(r: Report, t: datetime, level: str, msg: str) -> None:
    """处理一行带时间的日志, 按内容记到对应的计数里。"""
    if r.first is None:
        r.first = t
    r.last = t
    sec = (t - r.first).total_seconds()
    w = r.seconds.setdefault(int(sec), Window())
    if level in ('error', 'critical') and not r.first_error:
        r.first_error = f"{t:%H:%M:%S} {msg}"
    if msg.startswith('[Gimbal] Failed to write serial:') and not r.write_error:
        r.write_error = f"{t:%H:%M:%S} {msg}"
    if msg.startswith('[对时]') and (drop := DROP.search(msg)):
        r.dropped = (r.dropped or 0) + int(drop.group(1))
    if fit := FIT.fullmatch(msg):
        inputs, solved, valid, used = map(int, fit.groups())
        # 平滑量可能跨调用保留，写入次数不一定小于本期通过次数。
        if valid <= solved <= inputs and used <= inputs:
            r.fit_inputs = (r.fit_inputs or 0) + inputs
            r.fit_solved += solved
            r.fit_valid += valid
            r.fit_used += used
    if FRAME.match(msg):
        w.frames += 1
        r.main_start = sec if r.main_start is None else r.main_start
    elif msg.startswith("POSEPROBE "):
        add_abs(w.dist, DIST, msg)
    elif msg.startswith("PROBE "):
        add_abs(w.vyaw, VYAW, msg)
        add_abs(w.speed, SPEED, msg)
    elif msg.startswith("FIREPROBE CMD"):
        w.fires += 1
    elif msg.startswith("FIREPROBE SHOT"):
        r.shots += 1
    elif msg.startswith("[Gimbal] mode "):
        r.mode_switches += 1
    else:
        add_periodic(r, w, msg)
    w.lags += "Large dt" in msg
    r.pitch_clamps += msg.startswith("[pitch] 越界")
    if level in LEVELS and not msg.startswith(PERIODIC):
        note = f"[{LEVELS[level]}] {msg}"
        if r.main_start is None:
            r.startup += [] if note in r.startup else [note]
        else:
            r.warnings[NUMBER.sub(r"\1N", note)] += 1


def read_log(path: Path) -> Report:
    """逐行读日志, 把关心的数累加进 Report。"""
    r = Report()
    with path.open(encoding="utf-8", errors="replace") as f:
        for raw in f:
            line = (ANSI.sub("", raw) if "\x1b" in raw else raw).rstrip()
            if line:
                r.tail.append(line)
            m = HEAD.match(line)
            if m:
                add_line(r, datetime.fromisoformat(m.group(1)), m.group(2), m.group(3))
    return r
