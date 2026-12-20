"""在仓库根目录运行 python3 -B devTools/testSerialMonitor.py，不需要 pyserial。"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from serial_monitor import decode, read_frames

# 与电控 tests/pose_time.cpp 共用的测试数据；CRC 不由被测代码生成。
payload = bytes.fromhex("033412 0000803f 000000bf 0000803e 000000be 3333c341 0000")
v1 = b"\x5a\x53" + payload + bytes.fromhex("4b7c")
v2 = b"\x5a\x54" + payload + bytes.fromhex("efcdab89 dcfe 2193")
bad = bytearray(v2)
bad[27] ^= 1
buf = bytearray(b"\xff\x5a" + v1 + bad + v2[:29])
assert list(read_frames(buf)) == [v1]
buf.extend(v2[29:] + v1)
assert list(read_frames(buf)) == [v2, v1] and not buf
assert "pose_time_us" not in decode(v1)
assert decode(v2)["pose_time_us"] == 0x89abcdef
assert decode(v2)["pose_seq"] == 0xfedc
assert decode(v2)["crc"] == 0x9321
assert list(read_frames(bytearray(v1 + v2), 35)) == [v2]
