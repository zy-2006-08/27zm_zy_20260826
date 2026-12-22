"""仅在 simulate.sh 的临时 build 目录运行，用伪终端替代 STM32。"""
import os
from pathlib import Path
import pty
import select
import statistics
import struct
import subprocess
import sys
import time
import tty

sys.path.insert(0, '../tools')
from serial_monitor import crc16

master, slave = pty.openpty()
tty.setraw(slave)
proc = subprocess.Popen(['./rm_sim', os.ttyname(slave)])
try:
    seq = 0
    while proc.poll() is None:
        seq += 1
        body = struct.pack('<2sBH5fHIH', b'\x5a\x54', 0, 1, 1., 0., 0., 0., 24.4, 0,
                           (time.monotonic_ns() // 1000) & 0xffffffff, seq & 0xffff)
        if select.select([master], [master], [], 0)[1]:
            os.write(master, body + struct.pack('<H', crc16(body)))
        if select.select([master], [], [], .005)[0]:
            raise RuntimeError('仿真不得向电控写任何字节')
    if proc.returncode:
        raise SystemExit(f'rm_sim exit {proc.returncode}')
finally:
    if proc.poll() is None:
        proc.kill()
        proc.wait()
    os.close(master)
    os.close(slave)
stages = [tuple(map(int, line.split())) for line in Path('stages.tsv').read_text().splitlines()]
if len(stages) != 400 or not all(0 <= solve <= track and plan >= 0 for solve, track, plan in stages):
    raise ValueError('仿真分段计时不完整或嵌套时间异常')
observed = [(solve, track) for solve, track, _ in stages if solve]
if len(observed) != 377:
    raise ValueError('解算次数与场景不符')
for label, values in [('solve', [s for s, t in observed]), ('track_other', [t-s for s, t in observed]),
                      ('track_total', [t for s, t in observed]), ('plan_with_target', [p for _, _, p in stages if p])]:
    print(f'RM_SIM_US {label} n={len(values)} med={statistics.median(values)/1000:.3f} '
          f'p95={sorted(values)[(95*len(values)-1)//100]/1000:.3f}')
for row in Path('frames.tsv').read_text().splitlines():
    print('RM_FRAME', row, sep='\t')
print('RM_END zero_tx')
