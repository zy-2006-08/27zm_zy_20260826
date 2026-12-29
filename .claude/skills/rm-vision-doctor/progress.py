"""本机验收记录。只读本地文件，不连接设备，也不恢复上次的授权。"""
from datetime import datetime
import hashlib
import json
from pathlib import Path
import subprocess
import time


FOLDER = Path('logs/vision-doctor')
ITEMS = {
    'offline': '离线软件验收', 'device': '实机版本与接口', 'time': '时间戳与对时',
    'camera': '相机数据完整性', 'board': '棋盘单点', 'handeye': '手眼多点复核',
    'empty': '空场', 'static': '静止观测', 'slide': '平移观测', 'slow': '慢转观测',
    'fast': '快转观测', 'combo': '组合运动观测',
}
STATUS = {'pass': '通过', 'fail': '失败', 'uncertain': '证据不足'}
QA_CASES = {'board', 'empty', 'static', 'slide', 'slow', 'fast', 'combo'}


def snapshot():
    def git(*args):
        return subprocess.check_output(['git', *args]).decode().strip('\n')

    # 仅凭 HEAD 看不到未提交的代码和配置；笔记及运行日志不应触发复测。
    names = git('ls-files', '-z', '--cached', '--others', '--exclude-standard', '--',
                'assets', 'calibration', 'configs', 'devTools', 'hardware', 'src', 'tools',
                'vision', 'docker', '.claude/skills', '.vscode', 'CMakeLists.txt', '*.sh')
    digest = hashlib.sha256()
    for name in sorted(names.split('\0')[:-1]):
        path = Path(name)
        digest.update(name.encode() + b'\0')
        digest.update(hashlib.sha256(path.read_bytes()).digest() if path.is_file() else b'deleted')
    return dict(branch=git('branch', '--show-current') or 'HEAD', commit=git('rev-parse', 'HEAD'),
                digest=digest.hexdigest())


def _append(folder, version, item, rig, **fields):
    if item not in ITEMS or (item != 'offline' and not rig.strip()):
        raise ValueError('现场记录须指定检查项及本次设备标识 --rig')
    folder.mkdir(parents=True, exist_ok=True)
    row = dict(version=version, item=item, rig=rig, at=time.time_ns(), **fields)
    with (folder / 'history.jsonl').open('a', encoding='utf-8') as log:
        log.write(json.dumps(row, ensure_ascii=False) + '\n')


def latest(folder, rig):
    path = folder / 'history.jsonl'
    rows = {}
    if path.exists():
        with path.open(encoding='utf-8') as log:
            for line in log:
                row = json.loads(line)
                if row['item'] == 'offline' or row['rig'] == rig:
                    rows[row['item']] = row
    return rows


def begin(folder, version, item, rig=''):
    # 中途退出不能让上一次的通过状态继续显示为本轮通过。
    if rig and any(r['status'] == 'pending' and r['item'] != 'offline' for r in latest(folder, rig).values()):
        raise ValueError('还有未完成轮次，请先确认现场停稳并完成登记或作废')
    _append(folder, version, item, rig, status='pending')


def discard(folder, item, rig):
    row = latest(folder, rig).get(item)
    if not row or row['status'] != 'pending':
        raise ValueError('没有匹配的未完成轮次')
    _append(folder, row['version'], item, rig, status='discarded')


def record(folder, version, item, status, evidence, note, rig=''):
    if status not in STATUS or not note.strip():
        raise ValueError('须提供判定、依据和实测摘要')
    if not evidence.is_file() or not evidence.stat().st_size:
        raise ValueError('证据文件缺失或为空')
    data = evidence.read_bytes()
    if evidence.suffix.lower() == '.json':
        result = json.loads(data)
        verdict = result.get('status') if isinstance(result, dict) else None
        if item == 'handeye' and (not isinstance(result, dict) or not result.get('points')):
            raise ValueError('不能用单点代替手眼多点复核')
        if status == 'pass' and verdict != 'PASS':
            raise ValueError('JSON 证据未明确通过')
    _append(folder, version, item, rig, status=status, evidence=str(evidence.resolve()),
            sha256=hashlib.sha256(data).hexdigest(), note=' '.join(note.split()))


def finish(folder, version, item, status, evidence, note, rig):
    row = latest(folder, rig).get(item)
    if not row or row['status'] != 'pending' or row['version'] != version:
        raise ValueError('缺少同设备、同版本的未完成轮次，请核对后重新 begin')
    if not evidence.is_file() or evidence.stat().st_mtime_ns < row['at']:
        raise ValueError('缺少本轮新生成的证据，不能沿用旧报告')
    if item in QA_CASES or item == 'handeye':
        if evidence.suffix != '.json':
            raise ValueError('须使用本轮 QA 的 JSON 结果')
        if item == 'handeye':
            if not evidence.name.startswith('handeye-'):
                raise ValueError('不能用单点代替手眼多点复核')
        else:
            plan = json.loads(evidence.with_name('plan.json').read_text(encoding='utf-8'))
            if evidence.name != 'result.json' or not isinstance(plan, dict) or plan.get('case') != item:
                raise ValueError('QA 轮次与检查项不一致')
    record(folder, version, item, status, evidence, note, rig)


def summary(folder, version, rig=''):
    rows = latest(folder, rig)
    lines = [f"无弹验收 | {version['branch']} {version['commit'][:12]} | 工作区 {version['digest'][:12]}",
             f"设备：{rig or '未指定（不引用现场记录）'}"]
    todo = []
    for item, label in ITEMS.items():
        row = rows.get(item)
        state, detail = '未测', ''
        if row:
            when = datetime.fromtimestamp(row['at'] / 1e9).strftime('%Y-%m-%d %H:%M:%S')
            if row['status'] == 'pending':
                state, detail = '未完成', when if item == 'offline' else f'{when} 先确认已停稳，禁止自动续跑'
            elif row['status'] == 'discarded':
                state, detail = '未测（已作废）', when
            else:
                state = STATUS[row['status']]
                proof = Path(row['evidence'])
                if row['version'] != version:
                    state = '需复测（版本或工作区变化）'
                elif not proof.is_file() or hashlib.sha256(proof.read_bytes()).hexdigest() != row['sha256']:
                    state = '需复测（证据缺失或变化）'
                detail = f"{when} {row['version']['commit'][:12]} {row['note']} | {proof}"
        lines.append(f'{label} [{item}]：{state} {detail}'.rstrip())
        if state != '通过' and (item == 'offline' or rig):
            todo.append(label)
    lines.append('待核对：' + ('、'.join(todo) or ('请指定设备标识' if not rig else '无（仅限表内项目）')))
    lines.append('仅为历史记录，不代表现场授权。物理断能须每次重新确认；带动力响应、发射均不在验收范围。')
    return '\n'.join(lines)


def publish(version, rig=''):
    text = summary(FOLDER, version, rig)
    FOLDER.mkdir(parents=True, exist_ok=True)
    report = FOLDER / '进度.txt'
    report.write_text(text + '\n', encoding='utf-8')
    print(text, report, sep='\n')
