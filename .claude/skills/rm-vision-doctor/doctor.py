"""Mac 离线检查与仿真日志回放。此入口不访问 SSH、实体串口或相机。"""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
SKILLS = HERE.parent


def offline():
    for skill in ('rm-time-check', 'rm-bench-check', 'rm-vision-qa', 'rm-vision-doctor'):
        subprocess.run([sys.executable, '-B', '-m', 'unittest', 'discover', '-s', str(SKILLS / skill)], check=True)
    # 在临时副本试打补丁，源码变化破坏隔离时，在 SSH 前失败。
    sys.path[:0] = [str(SKILLS / s) for s in ('rm-time-check', 'rm-bench-check', 'rm-vision-qa')]
    import run as clock
    import shadow
    import instrument
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp)
        clock.bundle(out / 'time.tar.gz', 'SN123', '/dev/ttyACM0')
        clock.bundle(out / 'motion.tar.gz', 'SN123', '/dev/ttyACM0', motion=True)
        shadow.bundle(out, 'SN123', '/dev/ttyACM0')
        instrument.apply(out / 'overlay')
    print('PASS: 三套脚本与回放自测、快照打包和隔离补丁；未联网、未连接设备。')


def frame(row):
    fields = row.split('\t')[1:]
    if len(fields) != 23:
        raise ValueError('仿真帧列数不符')
    i, seen, boxes, state = int(fields[0]), fields[1] == '1', int(fields[10]), fields[11]
    def numbers(k, n):
        return list(map(float, fields[k:k+n])) if fields[k] else None
    corners = [numbers(j, 2) for j in range(2, 10, 2)]
    truth = [sum(x) / 4 for x in zip(*corners)]
    stage = ('静止建轨' if i < 60 else '横向移动' if i < 140 else '短遮挡' if i < 143 else
             '恢复跟踪' if i < 240 else '长遮挡' if i < 260 else '重新捕获')
    reason = '已注入四角，跟踪器更新位置' if seen else '未注入角点，暂用运动预测'
    if not fields[16]:
        reason = '当前无跟踪目标，不进入规划'
    elif fields[18] == '0':
        reason = '观测已过期（≥100 ms），保留跟踪但停止规划'
    elif not fields[19]:
        reason = '规划器本帧没有输出'
    elif state == 'detecting':
        reason = '仍在确认目标，已产生规划值；不代表电机动作'
    return dict(i=i, stage=stage, state=state, seen=seen, corners=corners, truth=truth,
                model=None if boxes < 0 else boxes, xyz=numbers(12, 3),
                error_mm=float(fields[15]) if fields[15] else None, tracked=numbers(16, 2),
                aim=numbers(19, 2), yaw=float(fields[21]) if fields[21] else None,
                pitch=float(fields[22]) if fields[22] else None, reason=reason)


def replay(log, output, commit):
    lines = log.read_text(errors='replace').splitlines()
    frames = [frame(s) for s in lines if s.startswith('RM_FRAME\t')]
    if lines.count('RM_END zero_tx') != 1 or [f['i'] for f in frames] != list(range(400)):
        raise ValueError('日志未完成或有缺帧、重复帧；不生成回放')
    tests = [f['model'] for f in frames if f['model'] is not None]
    errors = sorted(f['error_mm'] for f in frames if f['error_mm'] is not None)
    if len(errors) != 377 or len(tests) != 15:
        raise ValueError('模型抽样或 PnP 帧数与本版场景不符')
    checks = []
    def check(name, status, detail):
        checks.append(dict(name=name, status=status, detail=detail))
    check('真实模型 · 合成图', '观察', f'{sum(x > 0 for x in tests)}/{len(tests)} 张有返回框。只测绘制的红条和数字 3，不代表真机识别率。')
    check('PnP · 理想角点', '观察', f'{len(errors)} 帧，位置误差中位数 {errors[len(errors)//2]:.5f} mm。投影和反算共用同一套参数，不能证明实物标定准确。')
    short = all(f['state'] == 'temp_lost' and f['tracked'] for f in frames[140:143])
    expired = frames[243]['aim'] is not None and all(f['aim'] is None for f in frames[244:260])
    recovered = frames[259]['state'] == 'lost' and frames[270]['state'] == 'tracking'
    check('短遮挡', '通过' if short else '异常', '连续 3 帧无角点，检查能否维持临时跟踪。')
    check('长遮挡与恢复', '通过' if expired and recovered else '异常', '4.80 s 起遮挡 20 帧。检查 4.88 s（末次观测已满 100 ms）停止规划、丢失后重新建轨。')
    early = sum(f['state'] == 'detecting' and f['aim'] is not None for f in frames)
    check('规划器', '观察', f'共 {sum(f["aim"] is not None for f in frames)} 帧有规划值，含确认期 {early} 帧。可看 0.00 s 和 5.20 s。每帧调用一次，非车上线程频率。')
    check('虚拟串口', '通过', 'V2 固定姿态。未向伪终端回写指令；未连接相机、电机或发射机构。')
    data = dict(commit=commit, width=1440, height=1080, fps=50, frames=frames, checks=checks)
    template = (HERE / 'replay.html').read_text()
    if template.count('__REPORT__') != 1:
        raise ValueError('回放模板版本不匹配')
    payload = json.dumps(data, allow_nan=False, ensure_ascii=False).replace('<', '\\u003c')
    with output.open('x', encoding='utf-8') as f:
        f.write(template.replace('__REPORT__', payload))
    for c in checks:
        print(c['name'], c['status'], c['detail'])
    if any(c['status'] == '异常' for c in checks):
        raise SystemExit('存在异常，查看回放定位')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_subparsers(dest='action', required=True)
    actions.add_parser('offline')
    report = actions.add_parser('replay')
    report.add_argument('log', type=Path)
    report.add_argument('output', type=Path)
    report.add_argument('--commit', required=True, help='运行仿真时的视觉版本')
    args = parser.parse_args()
    if args.action == 'offline':
        if Path.cwd().resolve() != SKILLS.parent.parent:
            parser.error('请在视觉仓库根目录运行')
        offline()
    else:
        replay(args.log, args.output, args.commit)
