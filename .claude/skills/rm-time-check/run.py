"""在 Mac 仓库根目录运行；只向已确认的 SSH 主机上传隔离诊断副本。"""
import argparse
from pathlib import Path
import re
import subprocess
import tarfile
import tempfile

from check import check

HERE = Path(__file__).resolve().parent


def bundle(path, sn, port):
    sources = subprocess.check_output(['git', 'ls-files', 'hardware', 'tools'], text=True).splitlines()
    sources += ['src/FrameTiming.hpp'] + ['devTools/test' + name + '.cpp' for name in
                ('CameraClock', 'CameraTiming', 'ClockSync', 'GimbalFrameParser', 'PoseHistory', 'FrameTiming')]
    config = Path('configs/sb_long.yaml').read_text()
    for key, value in [('camera_sn', sn), ('com_port', port)]:
        if value:
            config, count = re.subn('^' + key + ':.*$', f'{key}: "{value}"', config, flags=re.M)
            if count != 1:
                raise ValueError('配置项缺失或重复: ' + key)
    copy = path.parent / 'sb_long.yaml'
    copy.write_text(config)
    with tarfile.open(path, 'w:gz') as archive:
        for file in sources:
            if not file.endswith(('.h', '.hpp', '.cpp', '.cc', '.so', 'CMakeLists.txt')):
                continue
            if Path(file).is_symlink() or not Path(file).is_file() or Path(file).resolve() != Path.cwd() / file:
                raise ValueError('拒绝打包非普通文件: ' + file)
            archive.add(file)
        archive.add(copy, 'configs/sb_long.yaml')
        for name in ('CMakeLists.txt', 'TimeCheck.cpp', 'remote.sh'):
            archive.add(HERE / name, name)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('host', help='已核实的 SSH 配置别名')
    p.add_argument('--devices', action='store_true', help='已确认隔离执行机构、独占设备及允许对时探测')
    p.add_argument('--sn')
    p.add_argument('--port')
    args = p.parse_args()
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]*', args.host):
        p.error('请使用 SSH 配置别名')
    if args.devices and not (re.fullmatch(r'[A-Za-z0-9_.-]+', args.sn or '') and
            re.fullmatch(r'/dev/(tty(ACM|USB)\d+|serial/by-id/[A-Za-z0-9_+.:-]+)', args.port or '')):
        p.error('硬件检查须明确 --sn 和 --port，禁止盲选')
    if not args.devices and (args.sn or args.port):
        p.error('不带 --devices 时只做软件检查，无需提供设备')
    out = Path(tempfile.mkdtemp(prefix='rm-time-check-'))
    print('Mac 日志目录:', out, flush=True)
    ssh = ['ssh', '-T', '-oBatchMode=yes', '-oStrictHostKeyChecking=yes', '-oConnectTimeout=8',
           '-oServerAliveInterval=5', '-oServerAliveCountMax=2', '-oClearAllForwardings=yes', args.host]

    def remote(label, command, limit, data=None):
        log = out / (label + '.log')
        print(label, '→', log, flush=True)
        with (out / 'commands.log').open('a') as history, log.open('wb') as f:
            print(label, command, file=history, flush=True)
            try:
                proc = subprocess.run(ssh + [command], stdin=data or subprocess.DEVNULL, stdout=f,
                                      stderr=subprocess.STDOUT, timeout=limit)
            except subprocess.TimeoutExpired:
                print(label, 'timeout', file=history)
                raise SystemExit('SSH 超时，停止后续检查，先确认远端已释放设备')
            print(label, 'exit=', proc.returncode, file=history)
        print(label, 'exit=', proc.returncode, flush=True)
        if proc.returncode:
            raise SystemExit('未通过，查看 ' + str(log))
        return log.read_text(errors='replace')

    archive = out / 'snapshot.tar.gz'
    bundle(archive, args.sn, args.port)
    info = subprocess.check_output(['git', 'rev-parse', 'HEAD'], text=True)
    (out / 'source.txt').write_text(args.host + '\n' + info + subprocess.check_output(['git', 'status', '--short'], text=True))
    work = remote('create', 'umask 077; test "$(uname -s)" = Linux && mktemp -d /tmp/rm-clock.XXXXXXXXXX', 20).strip()
    if not re.fullmatch(r'/tmp/rm-clock\.[a-zA-Z0-9]{10}', work):
        raise SystemExit('远端返回值异常，检查 create.log，不再执行')
    prefix = f'cd {work} && '
    with archive.open('rb') as data:
        build = remote('build', prefix + 'tar xzf - && timeout -k 5s 600s bash remote.sh build', 650, data)
    if not build.rstrip().endswith('RM_BUILD_DONE') or '100% tests passed, 0 tests failed out of 6' not in build:
        raise SystemExit('缺少完整的 6 项软件自测结果，停止检查')
    print('PASS: 隔离编译和软件自测（未接触设备）')
    if not args.devices:
        return
    for mode, seconds in [('camera', 15), ('listen', 10), ('sync', 15), ('both', 60)]:
        text = remote(mode, prefix + f'timeout -k 5s {seconds + 10}s bash remote.sh {mode} {seconds}', seconds + 40)
        try:
            summary = check(text, mode, seconds)
        except (ValueError, KeyError) as e:
            raise SystemExit(f'{mode} 未通过: {e}')
        with (out / 'results.txt').open('a') as f:
            print(summary, file=f)
        print('PASS:', summary, flush=True)
    print('四项静态对时检查通过；未验证曝光事件、绝对同步误差或运动控制。')


if __name__ == '__main__':
    main()
