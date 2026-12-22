from pathlib import Path
import subprocess
import tempfile
import unittest


class SerialTimeoutTest(unittest.TestCase):
    def test_unix_write_budget(self):
        # 只编译库里的计时与写循环。假时钟、假就绪和假写入，不打开设备。
        lib = Path(__file__).resolve().parents[3] / 'hardware/serial'
        src = (lib / 'src/impl/unix.cc').read_text()
        timer = src[src.index('MillisecondTimer::MillisecondTimer('):src.index('timespec MillisecondTimer::timespec_now()')]
        convert = src[src.index('timespec timespec_from_ms('):src.index('Serial::SerialImpl::SerialImpl(')]
        loop = src[src.index('size_t Serial::SerialImpl::write('):src.index('void Serial::SerialImpl::setPort(')]
        loop = loop.replace('Serial::SerialImpl::write(', 'send_sample(').replace('::write(', 'fake_write(')
        loop = loop.replace('pselect(', 'fake_select(')
        code = r'''
#include <sys/select.h>
#include <cerrno>
#include <iostream>
#include "serial/impl/unix.h"
using namespace serial;
static int now_ms, elapsed, ready, count, written;
static int64_t wait_ms;
timespec MillisecondTimer::timespec_now() {
  int t = now_ms;
  now_ms += elapsed;
  return {t / 1000, (t % 1000) * 1000000L};
}
static bool is_open_ = true;
static int fd_ = 0;
static Timeout timeout_ = Timeout::simpleTimeout(2);
static int fake_select(int, fd_set*, fd_set*, fd_set*, const timespec* t, const void*) {
  wait_ms = int64_t(t->tv_sec) * 1000 + t->tv_nsec / 1000000;
  if (++count > 1) return 0;
  errno = EINTR;
  return ready;
}
static ssize_t fake_write(int, const uint8_t*, size_t) { return written; }
''' + timer + convert + loop + r'''
int main() {
  int failures = 0;
  auto check = [&](const char* name, int start, int step, int event, int bytes, int budget, int result) {
    now_ms = start; elapsed = step; ready = event; written = bytes; count = 0;
    uint8_t sample[2]{};
    int got;
    try { got = send_sample(sample, sizeof sample); }
    catch (const SerialException&) { got = -1; }
    bool ok = count == 1 && wait_ms == budget && got == result;
    failures += !ok;
    std::cout << (ok ? "PASS " : "FAIL ") << name << " calls=" << count
              << " wait_ms=" << wait_ms << " expected=" << budget << " result=" << got << '\n';
  };
  check("positive", 0, 0, 0, 0, 2, 0);
  check("cross-second", 999, 1, 0, 0, 1, 0);
  check("expired", 0, 3, 0, 0, 0, 0);
  check("expired-ready", 999, 3, 1, 2, 0, 2);
  check("interrupted", 0, 1, -1, 0, 1, 0);
  check("short-write", 0, 2, 1, 1, 0, 1);
  check("disconnect", 0, 0, 1, -1, 2, -1);
  timeout_ = Timeout::simpleTimeout(0);
  check("zero-ready", 0, 0, 1, 2, 0, 2);
  return failures != 0;
}
'''
        with tempfile.TemporaryDirectory() as tmp:
            build = Path(tmp) / 'build'
            build.mkdir()
            subprocess.run(['c++', '-std=c++17', '-I', str(lib / 'include'), '-x', 'c++', '-', '-o', 'probe'],
                           cwd=build, input=code, text=True, check=True)
            subprocess.run(['./probe'], cwd=build, check=True, timeout=5)
