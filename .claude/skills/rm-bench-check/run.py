"""Mac 入口。默认仅本地构建，不启动 SSH、调试器或设备。"""
import argparse
import hashlib
from pathlib import Path
import re
import subprocess as sp
import sys
import tempfile

from shadow import bundle, HERE

TIME = HERE.parent / 'rm-time-check'
FW = Path('../twitch_gimbal').resolve()


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify_board(dump, build):
    if not dump.is_file() or dump.stat().st_size != 1048576:
        raise ValueError('需要本次从 0x08000000 读回的完整 1 MiB Flash 文件')
    board = dump.read_bytes()
    for mode in ('Debug', 'Release'):
        image = (build / mode / 'twitch_gimbal.bin').read_bytes()
        if image and board.startswith(image):
            return f'{mode} 固件镜像范围逐字节一致，镜像 SHA256={hashlib.sha256(image).hexdigest()}'
    raise ValueError('板端读回与本次两份固件均不一致；停止，禁止自动烧录')


def assess(text, frames, size):
    rows = re.findall(r'^RM_SHADOW aligned=(\d+) missed=(\d+) seen=(\d+) locked=(\d+)$', text, re.M)
    decoded = re.fullmatch(r'FRAMES total=(\d+) active=(\d+)', frames.strip())
    if len(rows) != 1 or not decoded or not text.rstrip().endswith('RM_SHADOW_DONE'):
        raise ValueError('主链或解析日志不完整')
    if any(token in text for token in ('[error]', '[critical]', 'Reconnecting serial', 'Reset usb', 'Failed to read serial')):
        raise ValueError('运行期间发生错误或重连，请核查 shadow.log')
    if text.count('[对时] receipt 观测至取图') < 12:
        raise ValueError('30 秒内有效跟踪周期日志不足，检查相机或串口断流')
    aligned, missed, seen, locked = map(int, rows[0])
    total, active = map(int, decoded.groups())
    if size != total * 29 or total < 100 or aligned < 100 or missed > aligned / 9:
        raise ValueError('有效样本不足，或对时丢弃率超过 10%')
    if not 10 <= locked <= aligned or not 10 <= seen <= aligned or not 10 <= active < total:
        raise ValueError(f'未充分覆盖有目标路径：检出 {seen}，稳定跟踪 {locked}，非零模式 {active}；检查静态靶、颜色及标定')
    return f'对齐 {aligned}，丢弃 {missed}，检出 {seen}，稳定跟踪 {locked}，文件解析 {total}，非零模式 {active}'


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('host', nargs='?')
    parser.add_argument('--devices', action='store_true', help='已获静态授权，含 A5 51 对时探测')
    parser.add_argument('--readback', type=Path)
    parser.add_argument('--sn')
    parser.add_argument('--port')
    args = parser.parse_args()
    if args.host is not None and not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]*', args.host):
        parser.error('SSH 别名不合法')
    if args.devices:
        if not (args.host and args.readback and re.fullmatch(r'[A-Za-z0-9_.-]+', args.sn or '') and
                re.fullmatch(r'/dev/(tty(ACM|USB)\d+|serial/by-id/[A-Za-z0-9_+.:-]+)', args.port or '')):
            parser.error('实机必须指定主机、--readback、--sn、--port')
    elif args.sn or args.port or args.readback:
        parser.error('未显式指定 --devices')
    if HERE.parents[2] != Path.cwd():
        parser.error('请先进入视觉仓库根目录')
    out = Path(tempfile.mkdtemp(prefix='rm-bench-'))
    print('Mac 证据目录:', out, flush=True)
    with (out / 'source.txt').open('w') as f:
        for repo in (Path.cwd(), FW):
            print(repo, file=f, flush=True)
            sp.run(['git', 'status', '-sb'], cwd=repo, stdout=f, check=True)
            sp.run(['git', 'rev-parse', 'HEAD'], cwd=repo, stdout=f, check=True)
            if sp.check_output(['git', 'branch', '--show-current'], cwd=repo, text=True).strip() != 'feat/gimbal-time-sync':
                raise ValueError('分支不符，先检查代码版本')
    sp.run(['bash', HERE / 'firmware.sh', FW, out / 'fw'], check=True)
    if args.devices:
        match = verify_board(args.readback, out / 'fw/build')
        (out / 'board.txt').write_text(match + '\n读回 SHA256=' + sha(args.readback) + '\n')
        print(match, flush=True)
    archive = bundle(out, args.sn or 'NO_DEVICE', args.port or '/dev/null')
    (out / 'snapshot.sha256').write_text(sha(archive) + '\n')
    if not args.host:
        print('仅 Mac 构建与打包通过；未连接小电脑或硬件。')
        return

    ssh = ['ssh', '-T', '-oBatchMode=yes', '-oStrictHostKeyChecking=yes', '-oConnectTimeout=8',
           '-oServerAliveInterval=5', '-oServerAliveCountMax=2', '-oClearAllForwardings=yes', args.host]

    def run(label, cmd, limit, data=None, binary=False, cwd=None):
        log = out / label
        print(label, '→', log, flush=True)
        with log.open('wb') as f, (out / 'commands.log').open('a') as history:
            print(label, cmd, file=history, flush=True)
            proc = sp.run(cmd, cwd=cwd, stdin=data or sp.DEVNULL, stdout=f, stderr=None if binary else sp.STDOUT, timeout=limit)
            print(label, 'exit=', proc.returncode, file=history)
            proc.check_returncode()
        if not binary:
            return log.read_text(errors='replace')

    work = run('create.log', ssh + ['umask 077; test "$(uname -s)" = Linux && mktemp -d /tmp/rm-bench.XXXXXXXXXX'], 20).strip()
    if not re.fullmatch(r'/tmp/rm-bench\.[a-zA-Z0-9]{10}', work):
        raise ValueError('远端临时目录异常')
    prefix = f'cd {work} && '
    with archive.open('rb') as data:
        build = run('build.log', ssh + [prefix + 'tar xzf - && timeout -k 5s 1200s bash bench.sh build'], 1260, data)
    if not build.rstrip().endswith('RM_BENCH_BUILT'):
        raise ValueError('没有原版及隔离版完整编译证据')
    time_cmd = [sys.executable, '-B', TIME / 'run.py', args.host]
    if args.devices:
        time_cmd += ['--devices', '--sn', args.sn, '--port', args.port]
    run('time.log', time_cmd, 1000)
    if not args.devices:
        print('双端软件构建及对时自测通过，未运行实机测试。')
        return
    text = run('shadow.log', ssh + [prefix + 'timeout -k 5s 90s bash bench.sh shadow'], 115)
    capture = out / 'shadow.bin'
    run(capture.name, ssh + [prefix + 'cat build/shadow.bin'], 30, binary=True)
    if sha(capture) + '  shadow.bin' not in text.splitlines():
        raise ValueError('回传文件摘要不符')
    frames = run('frames.log', [out / 'fw/build/check_frames', capture], 15, cwd=out / 'fw/build')
    summary = assess(text, frames, capture.stat().st_size)
    (out / 'results.txt').write_text('静态主链通过：' + summary + '\n未验证运动、真实控制下行及发射。\n')
    print((out / 'results.txt').read_text())


if __name__ == '__main__':
    try:
        main()
    except (ValueError, OSError, sp.SubprocessError) as exc:
        sys.exit(f'未通过：{exc}。保留日志；中断或超时先确认远端释放设备。')
