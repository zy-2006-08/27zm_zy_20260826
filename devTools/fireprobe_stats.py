#!/usr/bin/env python3
"""FIREPROBE 统计: 请求上升沿记录中的队列目标估计角度与估计转速。

用法: python3 devTools/fireprobe_stats.py build/logs/<某次>.log

新旧格式的 CMD 行均统计 face，忽略可选的 pface。拟合只用 |vyaw| >= 1.57 rad/s 的记录。
当前电控源码中的弹速为固定值，非实测。
"""
import collections
import math
import re
import statistics as st
import sys

PAT = re.compile(
    r"FIREPROBE (\w+) face=([-\d.]+)(?: pface=[-\d.]+)? id=(-?\d+) yaw_err=([-\d.]+) "
    r"pitch_err=([-\d.]+) vyaw=([-\d.]+) r=([-\d.]+)")


def main(path):
    rows = []
    with open(path, errors="ignore") as log:
        for line in log:
            m = PAT.search(line)
            if m and m.group(1) == "CMD":
                face, _, ye, pe, vy, r = (float(x) for x in m.groups()[1:])
                rows.append((face, ye, pe, vy, r))

    spin = [x for x in rows if abs(x[3]) >= 1.57]
    print(f"匹配到 CMD 请求上升沿记录 {len(rows)} 条，其中 |vyaw|>=1.57 的有 {len(spin)} 条")
    print("face 是队列目标的估计角度，不是实际动作时刻的测量值。")
    if not spin:
        return

    buckets = collections.defaultdict(list)
    for x in spin:
        buckets[round(x[3])].append(x)
    print(f"{'vyaw':>5} {'n':>4} {'face均值':>8} {'face标准差':>9} {'yaw_err':>8} {'pitch_err':>9}")
    for k in sorted(buckets):
        v = buckets[k]
        f = [a[0] for a in v]
        print(f"{k:5d} {len(v):4d} {st.mean(f):8.1f} {st.pstdev(f):9.1f} "
              f"{st.mean(a[1] for a in v):8.2f} {st.mean(a[2] for a in v):9.2f}")

    # 过原点最小二乘: face_rad = -vyaw * tau
    num = sum(-a[3] * math.radians(a[0]) for a in spin)
    den = sum(a[3] * a[3] for a in spin)
    tau = num / den
    print(f"\n拟合系数 tau = {tau * 1e3:+.1f} ms（不能据此判断实际动作早晚）")


if __name__ == "__main__":
    main(sys.argv[1])
