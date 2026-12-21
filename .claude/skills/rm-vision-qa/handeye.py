"""用独立量得的棋盘中心验证生效的相机到云台变换；不拟合、不改参数。"""
import csv
import hashlib
import json
import math
import re
from statistics import median

from score import _p95


def point(path, xyz):
    points, errors, times = [], [], []
    last = None
    with path.open(newline='') as f:
        rows = csv.reader(f, strict=True)
        if next(rows, None) != 't_us,session,frame,x,y,z,rms_px'.split(','):
            raise ValueError('棋盘 CSV 表头不符')
        for row in rows:
            if len(row) != 7:
                raise ValueError('棋盘数据列数异常')
            t, session, frame = map(int, row[:3])
            if min(t, session, frame) < 0 or (last and (t <= times[-1] or session != last[0] or frame <= last[1])):
                raise ValueError('时间/帧号异常或相机重连，请重采')
            last = session, frame
            times.append(t)
            if not any(row[3:]):
                continue
            x, y, z, rms = map(float, row[3:])
            if rms < 0 or not all(map(math.isfinite, (x, y, z, rms))):
                raise ValueError('棋盘解算无效')
            points.append((x, y, z))
            errors.append(rms)
    m = dict(frames=len(times), valid=len(points), duration_s=(times[-1]-times[0])/1e6 if times else 0,
             coverage_pct=100*len(points)/len(times) if times else 0)
    def result(status, *issues):
        return dict(status=status, failures=list(issues), metrics=m)
    if m['duration_s'] < 8 or len(points) < 20 or m['coverage_pct'] < 80:
        return result('INCOMPLETE', '有效棋盘样本不足：检查内角点数、照明、完整视野后重采')
    center = list(map(median, zip(*points)))
    m.update(center_m=center, rms_p95_px=_p95(errors),
             jitter_p95_mm=1000*_p95(math.dist(p, center) for p in points))
    if m['rms_p95_px'] > 1 or m['jitter_p95_mm'] > 15:
        return result('FAIL', '先查板面平整、焦距、曝光、固定、分辨率和内参，不据此要求重标手眼')
    if not xyz:
        return result('INCOMPLETE', '缺少独立尺量坐标；像素误差不能证明手眼正确')
    if len(xyz) != 3 or not all(map(math.isfinite, xyz)) or xyz[0] <= 0:
        raise ValueError('独立参考坐标无效')
    m['bias_mm'] = [1000*(v-ref) for v, ref in zip(center, xyz)]
    m['error_p95_mm'] = 1000*_p95(math.dist(p, xyz) for p in points)
    if m['error_p95_mm'] > 30:
        return result('FAIL', '中心误差 P95 超过 30 mm，先复核格长、转轴原点、轴向和尺量，再同点复测')
    return result('PASS')


def review(out, tokens):
    reports, refs, missed = {}, [], []
    def verdict(status, advice):
        return dict(status=status, advice=advice, points=reports)
    hashes = set()
    for token in tokens:
        if not re.fullmatch('[0-9a-f]{10}', token):
            raise ValueError('无效轮次编号')
        run = out / token
        plan = json.loads((run / 'plan.json').read_text())
        path = run / 'data.csv'
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        if (plan['case'] != 'board' or (run / 'discarded').exists() or digest in hashes or
                digest != json.loads((run / 'result.json').read_text())['sha256']):
            raise ValueError('非棋盘、重复、作废或数据校验失败')
        hashes.add(digest)
        xyz = plan['xyz']
        r = reports[token] = point(path, xyz)
        if r['status'] != 'INCOMPLETE' and 'error_p95_mm' in r['metrics']:
            refs.append(xyz)
            if r['status'] == 'FAIL':
                missed.append(xyz)
    if any(r['status'] == 'FAIL' and 'error_p95_mm' not in r['metrics'] for r in reports.values()):
        return verdict('FAIL', '图像质量或稳定性未通过，先排除棋盘、内参和机械问题再复测')
    if missed:
        repeated = any(math.dist(a, b) <= .005 for i, a in enumerate(missed) for b in missed[:i])
        multiple = any(math.dist(a, b) >= .10 for a in missed for b in missed)
        if repeated and multiple:
            return verdict('FAIL', '多位置超差且同点复测仍超差。若已独立核实内参、格长、轴向、尺量和安装，建议重新手眼标定，之后用新留出点复验')
        return verdict('FAIL', '位置超差：先核实参考和配置，独立重测超差点并补测其他位置，暂不判定手眼错误')
    distinct = []
    for p in refs:
        if all(math.dist(p, q) >= .10 for q in distinct):
            distinct.append(p)
    if len(refs) != len(tokens) or len(distinct) < 5:
        return verdict('INCOMPLETE', '需至少五个独立有效位置（间隔 ≥10 cm），缺失或未尺量的点需补测')
    xs, ys, zs = zip(*distinct)
    if max(xs)-min(xs) < .5 or min(ys) > -.10 or max(ys) < .10 or min(zs) > -.10 or max(zs) < .10:
        return verdict('INCOMPLETE', '补测远近、左右、上下；同一方向重复测量不足以验证旋转')
    # 只沿一条斜线摆点时，绕该线的旋转可能被漏掉。
    _, y, z = distinct[0]
    if max(abs((a-y)*(d-z)-(b-z)*(c-y)) for _, a, b in distinct for _, c, d in distinct) < .01:
        return verdict('INCOMPLETE', '横向和高度方向覆盖不足，请分别向左、右、上、下摆板，不要只沿斜线移动')
    return verdict('PASS', '本配置在这些独立静态位置通过，暂不建议重标；不是动态手眼、IMU 或跟随精度证明')
