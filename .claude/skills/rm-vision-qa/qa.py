"""Mac 端：准备、说明、单轮采集、确认停止后评分。每个动作都单独调用。"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import secrets
import shlex
import subprocess as sp
import sys
import tarfile
import tempfile

import instrument
import score

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'rm-bench-check'))
from shadow import bundle

INSTRUCTIONS = {
    'board': '单块平整棋盘格，完整可见，固定在本次实测坐标，不要移动。',
    'empty': '移走所有装甲板及目标车，保持灯光不变。',
    'static': '单一目标正对相机，在实测位置静止，保持完整可见。',
    'slide': '不旋转，沿标记线左右匀速往返，不出画。',
    'slow': '中心位置固定，在已确认的低速档持续自转。',
    'fast': '中心位置固定，在已确认安全的较高转速档持续自转。',
    'combo': '在标记线内边平移边自转，保持车体在画面内。',
}
STOP = '可以让目标停下了。请确认已停稳；若本轮动作或画面不符合要求，请说“作废”。'


def save(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + '\n')


def pack(out, sn, port):
    snapshot = bundle(out, sn, port)
    instrument.apply(out / 'overlay')
    archive = out / 'qa.tar.gz'
    with tarfile.open(archive, 'w:gz') as tar:
        tar.add(snapshot, 'snapshot.tar.gz')
        tar.add(out / 'overlay', 'quality-overlay')
        for name in ('BoardCheck.cpp', 'qa.sh'):
            tar.add(HERE / name, name)
    return archive


def ssh(host, cmd, log, timeout, data=None, binary=False):
    if not re.fullmatch('[A-Za-z0-9][A-Za-z0-9_.-]*', host):
        raise ValueError('SSH 别名无效')
    with log.open('xb') as f:
        sp.run(['ssh', '-T', '-oBatchMode=yes', '-oStrictHostKeyChecking=yes', '-oConnectTimeout=8',
                '-oClearAllForwardings=yes', host, cmd], stdin=data or sp.DEVNULL, stdout=f,
               stderr=None if binary else sp.STDOUT, timeout=timeout, check=True)
    return '' if binary else log.read_text(errors='replace')


def remote(work):
    if not re.fullmatch(r'/tmp/rm-qa\.[a-zA-Z0-9]{10}', work):
        raise ValueError('临时目录异常')
    return 'cd ' + work + ' && '


def prepare(a):
    if HERE.parents[2] != Path.cwd() or not re.fullmatch('[a-zA-Z0-9_.-]+', a.sn):
        raise ValueError('请在视觉仓库根目录执行，提供相机完整 SN')
    if a.port and not re.fullmatch(r'/dev/(tty(ACM|USB)\d+|serial/by-id/[A-Za-z0-9_+.:-]+)', a.port):
        raise ValueError('串口路径无效')
    if a.trt_project and (not Path(a.trt_project).is_absolute() or '..' in Path(a.trt_project).parts):
        raise ValueError('--trt-project 必须是 Jetson 上的工程绝对路径')
    cols, rows, mm = a.grid
    if not (cols.is_integer() and rows.is_integer() and 3 <= cols <= 256 and 3 <= rows <= 256
            and 0 < mm < 1000 and 0 < a.fps < 10000):
        raise ValueError('内角点数、实测格长或最低帧率无效')
    out = Path(tempfile.mkdtemp(prefix='rm-qa-'))
    print('本地会话：', out, flush=True)
    archive = pack(out, a.sn, a.port or '/dev/null')
    work = ssh(a.host, 'umask 077; test "$(uname -s)" = Linux && mktemp -d /tmp/rm-qa.XXXXXXXXXX',
               out / 'create.log', 20).strip()
    with archive.open('rb') as data:
        log = ssh(a.host, remote(work) + 'tar xzf - && tar xzf snapshot.tar.gz && timeout -k 5s 1200s bash qa.sh build '
                  + shlex.quote(a.trt_project),
                  out / 'build.log', 1260, data)
    if not log.rstrip().endswith('QA_BUILT'):
        raise ValueError('未通过编译和棋盘自检')
    save(out / 'session.json', dict(host=a.host, work=work, sn=a.sn, port=a.port,
         backend='TensorRT (GPU)' if a.trt_project else 'OpenVINO (CPU)',
         grid=[int(cols), int(rows), mm], fps=a.fps, sha256=hashlib.sha256(archive.read_bytes()).hexdigest()))
    print('准备完成，未打开设备。')


def plan(a, session, pending):
    if pending.exists():
        raise ValueError('上一轮未确认停止，不可开始下一轮')
    board = a.case == 'board'
    if not board and (not session['port'] or not a.name or not a.color):
        raise ValueError('视觉工况需确认串口、目标编号和颜色')
    if a.xyz and (a.case not in ('board', 'static') or not all(map(math.isfinite, a.xyz)) or a.xyz[0] <= 0):
        raise ValueError('仅板或静止目标可填实测坐标，正前方 X 须为正')
    token = secrets.token_hex(5)
    run = a.out / token
    run.mkdir()
    save(run / 'plan.json', dict(case=a.case, name=a.name, color=a.color, xyz=a.xyz, note=a.note))
    pending.write_text(token)
    print(token, a.case, a.name or '', a.color or '', a.note, '参考坐标(m)：', a.xyz)
    print(INSTRUCTIONS[a.case], '采集约', 10 if board else 30, '秒。等待“就绪”，尚未打开设备。')


def collect(s, run, p):
    board = p['case'] == 'board'
    if not board and not s.get('backend'):
        raise ValueError('旧会话未核对推理后端，请重新 prepare')
    args = ['board', run.name, *map(str, s['grid'])] if board else ['vision', run.name, p['name'], p['color']]
    (run / 'started').touch(exist_ok=False)
    limit = 30 if board else 60
    text = ssh(s['host'], remote(s['work']) + f'timeout -k 3s {limit}s bash qa.sh ' + shlex.join(args),
               run / 'capture.log', limit + 12)
    if not text.rstrip().endswith('QA_DONE') or any(t in text for t in (
            '[error]', '[critical]', 'Reconnecting serial', 'Reset usb', 'Failed to read serial')):
        raise ValueError('采集异常或设备重连，见 capture.log')
    if not board:
        if re.findall(r'\[YOLO\] yolov8 推理后端: (TensorRT \(GPU\)|OpenVINO \(CPU\))', text) != [s['backend']]:
            raise ValueError('推理后端与本轮准备不符，见 capture.log')
        summary = re.findall(r'^RM_SHADOW aligned=(\d+) missed=\d+ seen=\d+ locked=\d+$', text, re.M)
        if len(summary) != 1:
            raise ValueError('缺少唯一的跟踪汇总，见 capture.log')
        colors = re.findall(r'^QA_COLOR checked=(\d+) mismatch=(\d+)$', text, re.M)
        if len(colors) != 1 or colors[0][0] != summary[0] or int(colors[0][1]) > int(summary[0]):
            raise ValueError('电控敌色统计缺失或不一致，见 capture.log')
    (run / 'done').touch()


def analyze(s, run, p):
    if not (run / 'done').exists():
        raise ValueError('未完整采集，本轮作废')
    csv = run / 'data.csv'
    src = 'build/' + run.name + '/data.csv'
    ssh(s['host'], remote(s['work']) + 'cat ' + src, csv, 25, binary=True)
    digest = hashlib.sha256(csv.read_bytes()).hexdigest()
    if digest + '  ' + src[6:] not in (run / 'capture.log').read_text(errors='replace').splitlines():
        raise ValueError('CSV 校验失败')
    if p['case'] == 'board':
        from handeye import point
        result = point(csv, p['xyz'])
    else:
        result = score.analyze(csv, p['case'], p['xyz'], s['fps'])
        text = (run / 'capture.log').read_text(errors='replace')
        if s.get('backend'):
            checked, mismatch = map(int, re.search(r'^QA_COLOR checked=(\d+) mismatch=(\d+)$', text, re.M).groups())
            result.update(backend=s['backend'], fixed_color=p['color'],
                          color_checked_frames=checked, color_mismatch_frames=mismatch)
            if mismatch:
                result['status'] = 'FAIL'
                result['failures'].append(f'电控敌色与台架板色不符 {mismatch}/{checked} 帧（含预热），固定颜色观测不能证明自动选色正常')
        if p['case'] == 'empty':
            locked = int(re.search(r'^RM_SHADOW .* locked=(\d+)$', text, re.M)[1])
            result['metrics']['all_locked_frames'] = locked
            if locked:
                result['status'] = 'FAIL'
                result['failures'].append(f'空场出现 {locked} 帧稳定锁定（任意编号，含预热），要求为 0')
    result['sha256'] = digest
    save(run / 'result.json', result)
    print((run / 'result.json').read_text())
    return result['status'] == 'PASS'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='cmd', required=True)
    prep = sub.add_parser('prepare')
    prep.add_argument('host')
    prep.add_argument('--sn', required=True)
    prep.add_argument('--port')
    prep.add_argument('--trt-project', default='', help='Jetson 上含 assets/yolov8_fp16.engine 的只读工程目录')
    prep.add_argument('--grid', nargs=3, type=float, required=True, metavar=('COLS','ROWS','MM'))
    prep.add_argument('--fps', type=float, default=60)
    for cmd in ('plan', 'collect', 'stopped', 'discard', 'handeye'):
        subp = sub.add_parser(cmd)
        subp.add_argument('out', type=Path)
        if cmd == 'plan':
            subp.add_argument('case', choices=INSTRUCTIONS)
            subp.add_argument('--xyz', type=float, nargs=3)
            subp.add_argument('--name', choices='one two three four five sentry outpost base'.split())
            subp.add_argument('--color', choices=['red', 'blue'])
            subp.add_argument('--note', required=True)
        elif cmd == 'handeye':
            subp.add_argument('tokens', nargs='+')
        else:
            subp.add_argument('token')
            if cmd == 'collect':
                subp.add_argument('--ready', action='store_true', required=True)
    a = parser.parse_args()
    if a.cmd == 'prepare':
        return prepare(a)
    session = json.loads((a.out / 'session.json').read_text())
    pending = a.out / 'pending'
    if a.cmd == 'plan':
        return plan(a, session, pending)
    if a.cmd == 'handeye':
        from handeye import review
        if pending.exists():
            raise ValueError('请先确认目标已停稳')
        result = review(a.out, a.tokens)
        path = a.out / ('handeye-' + secrets.token_hex(5) + '.json')
        save(path, result)
        print(path, path.read_text())
        return int(result['status'] != 'PASS')
    if not re.fullmatch('[0-9a-f]{10}', a.token) or pending.read_text() != a.token:
        raise ValueError('不是本轮编号，禁止复用')
    run = a.out / a.token
    p = json.loads((run / 'plan.json').read_text())
    if a.cmd == 'collect':
        try:
            collect(session, run, p)
        finally:
            print(STOP, flush=True)
        return
    if a.cmd == 'discard':
        (run / 'discarded').touch()
        pending.unlink()
        return
    if not (run / 'started').exists():
        raise ValueError('尚未采集，请先确认就绪或作废')
    pending.unlink()
    return int(not analyze(session, run, p))


if __name__ == '__main__':
    sys.exit(main())
