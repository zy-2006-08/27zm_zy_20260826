"""在 Mac 仓库根目录运行；只向已确认的 SSH 主机上传隔离诊断副本。"""
import argparse
from pathlib import Path
import re
import subprocess
import sys
import tarfile
import tempfile

from check import check

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / 'devTools'))
from snapshot_files import snapshot


def motion_copy(file, folder):
    # Only instrument the private motion snapshot. Refuse a changed driver rather than silently mispatching it.
    text = Path(file).read_text()
    if file.endswith('/gimbal.cpp'):
        changes = [
            ('#include "gimbal.hpp"', '#include "gimbal.hpp"\n#include "MotionLog.hpp"'),
            ('return serial_.write(reinterpret_cast<const uint8_t *>(&sb_tx_data_), sizeof(sb_tx_data_));', 'std::abort(); return std::size_t{0};'),
            ('history_.push(t, q);', '''history_.push(t, q);
      motion::pose(state_, q_);'''),
            ('parser_.reset();', 'motion::broken = true;\n    parser_.reset();')]
    else:
        changes = [
            ('if (was_grabbing) reset_usb();', 'if (was_grabbing) return;'),
            ('selected = device;', '''const auto & model = device->SpecialInfo.stUsb3VInfo.chModelName;
        if (std::string_view(reinterpret_cast<const char *>(model), strnlen(reinterpret_cast<const char *>(model), sizeof(model))) != "MV-CS016-10UC") return;
        selected = device;''')]
        # Observe the existing camera settings, never program them during a motion trial.
        first = text.index('    set_enum_value("BalanceWhiteAuto"')
        last = text.index('    ret = MV_CC_StartGrabbing', first)
        text = text[:first] + '''    MVCC_ENUMVALUE automatic{}, trigger{};
    MVCC_FLOATVALUE rate{};
    if (MV_CC_GetEnumValue(handle_, "ExposureAuto", &automatic) != MV_OK || automatic.nCurValue ||
        MV_CC_GetEnumValue(handle_, "TriggerMode", &trigger) != MV_OK || trigger.nCurValue ||
        MV_CC_GetFloatValue(handle_, "ResultingFrameRate", &rate) != MV_OK ||
        !(std::abs(rate.fCurValue - 120) < 1)) {
      MV_CC_CloseDevice(handle_);
      MV_CC_DestroyHandle(handle_);
      handle_ = nullptr;
      return;
    }
''' + text[last:]
    for old, new in changes:
        if text.count(old) != 1:
            raise ValueError('诊断副本与驱动不兼容: ' + file)
        text = text.replace(old, new)
    if file.endswith('/gimbal.cpp') and (text.count('serial_.write') != 1 or 'serial_.write(reinterpret_cast<const uint8_t *>(&request)' not in text):
        raise ValueError('不是仅对时发送的副本')
    result = folder / Path(file).name
    result.write_text(text)
    return result


def bundle(path, sn, port, motion=False):
    sources = snapshot(['hardware', 'tools'])
    tests = ['src/FrameTiming.hpp'] + ['devTools/test' + name + '.cpp' for name in
             ('CameraClock', 'CameraTiming', 'ClockSync', 'GimbalFrameParser', 'PoseHistory', 'FrameTiming')]
    config = Path('configs/AutoAim.yaml').read_text()
    if motion:
        config, count = re.subn('^camera_name:.*$', 'camera_name: "hikrobot"', config, flags=re.M)
        if count != 1:
            raise ValueError('缺少唯一相机配置')
    for key, value in [('camera_sn', sn), ('com_port', port)]:
        if value:
            config, count = re.subn('^' + key + ':.*$', f'{key}: "{value}"', config, flags=re.M)
            if count != 1:
                raise ValueError('配置项缺失或重复: ' + key)
    copy = path.parent / 'AutoAim.yaml'
    copy.write_text(config)
    with tarfile.open(path, 'w:gz') as archive:
        for file in sources + tests:
            if not file.endswith(('.h', '.hpp', '.cpp', '.cc', '.so', 'CMakeLists.txt')):
                continue
            if file in tests and (not Path(file).is_file() or Path(file).resolve() != Path.cwd() / file):
                raise ValueError('拒绝打包非普通文件: ' + file)
            if motion and file in ('hardware/gimbal/gimbal.cpp', 'hardware/hikrobot/hikrobot.cpp'):
                archive.add(motion_copy(file, path.parent), file)
            else:
                archive.add(file)
        archive.add(copy, 'configs/AutoAim.yaml')
        for name in ('CMakeLists.txt', 'TimeCheck.cpp', 'remote.sh'):
            archive.add(HERE / name, name)
        if motion:
            for name in ('Motion.cpp', 'MotionLog.hpp', 'FlowRotation.hpp', 'testFlowRotation.cpp'):
                archive.add(HERE / name, name)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('host', help='已核实的 SSH 配置别名')
    p.add_argument('--devices', action='store_true', help='已确认隔离执行机构、独占设备及允许对时探测')
    p.add_argument('--prepare-motion', action='store_true', help='仅编译无棋盘格对时副本，不打开设备')
    p.add_argument('--scene', type=Path, help='本轮仅授权静止画面检查，不开串口，不需转动')
    p.add_argument('--motion', type=Path, help='复用以上准备好的 Mac 日志目录')
    p.add_argument('--axis', choices=['yaw', 'pitch'])
    p.add_argument('--ready', action='store_true', help='仅本轮已断能且已授权指定检查；动态采集另需授权转动与时钟探测')
    p.add_argument('--sn')
    p.add_argument('--port')
    args = p.parse_args()
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]*', args.host):
        p.error('请使用 SSH 配置别名')
    if sum(bool(x) for x in (args.devices, args.prepare_motion, args.motion, args.scene)) > 1:
        p.error('静态、动态准备和单轮采集不能混用')
    if bool(args.motion or args.scene) != args.ready or bool(args.motion) != bool(args.axis):
        p.error('静止预检用 --scene 目录 --ready；动态采集用 --motion 目录 --axis yaw或pitch --ready')
    if (args.devices or args.prepare_motion) and not (re.fullmatch(r'[A-Za-z0-9_.-]+', args.sn or '') and
            re.fullmatch(r'/dev/(tty(ACM|USB)\d+|serial/by-id/[A-Za-z0-9_+.:-]+)', args.port or '')):
        p.error('硬件检查须明确 --sn 和 --port，禁止盲选')
    if not (args.devices or args.prepare_motion) and (args.sn or args.port):
        p.error('只在 --devices 或 --prepare-motion 时传入设备')
    out = args.motion or args.scene or Path(tempfile.mkdtemp(prefix='rm-time-check-'))
    print('Mac 日志目录:', out, flush=True)
    ssh = ['ssh', '-T', '-oBatchMode=yes', '-oStrictHostKeyChecking=yes', '-oConnectTimeout=8',
           '-oServerAliveInterval=5', '-oServerAliveCountMax=2', '-oClearAllForwardings=yes', args.host]

    def remote(label, command, limit, data=None):
        log = out / (label + '.log')
        print(label, '→', log, flush=True)
        with (out / 'commands.log').open('a') as history, log.open('xb') as f:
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

    if args.motion or args.scene:
        host, work = (out / 'motion.session').read_text().splitlines()
        if host != args.host or not re.fullmatch(r'/tmp/rm-clock\.[a-zA-Z0-9]{10}', work):
            p.error('主机或已准备的目录不符')
        scene_ok = out / 'scene.ok'
        if args.scene:
            from align import quality
            try:
                text = remote('scene', f'cd {work} && timeout -k 3s 15s bash remote.sh scene', 30)
            finally:
                if (out / 'scene.log').is_file():
                    quality((out / 'scene.log').read_text(errors='replace').splitlines())
            counts = re.findall(r'^SCENE usable=(\d+) pairs=(\d+) expected=240$', text, re.M)
            if (not text.rstrip().endswith('RM_SCENE_DONE') or len(counts) != 1 or
                    not 204 <= int(counts[0][0]) <= int(counts[0][1]) == text.count('QUALITY ')):
                raise SystemExit('静止画面检查不完整，不要开始转动')
            scene_ok.write_text(work)
            print('静止画面通过。请等待下一轮明确确认，不自动转动或采集。')
            return
        if not scene_ok.is_file() or scene_ok.read_text() != work:
            p.error('本次副本尚未通过静止画面预检，不能转动')
        try:
            text = remote(args.axis, f'cd {work} && timeout -k 3s 38s bash remote.sh motion', 55)
            if not text.rstrip().endswith('RM_MOTION_DONE'):
                raise SystemExit('动态采集不完整，作废')
        finally:
            print('可以停止手动转动云台了。确认已停稳后再分析，不自动开始下一轮。', flush=True)
        return
    archive = out / 'snapshot.tar.gz'
    bundle(archive, args.sn, args.port, args.prepare_motion)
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
    if args.prepare_motion:
        if 'RM_FLOW_TEST_OK' not in build:
            raise SystemExit('光流自测不完整')
        (out / 'motion.session').write_text(args.host + '\n' + work + '\n')
        print('动态副本就绪，尚未采集。每轮等用户明确确认后单独运行。')
        return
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
