"""Mac 端判断诊断日志。只判断观察窗口内的时钟链路，不判断机械动作或绝对精度。"""
import statistics


def check(text, mode, seconds):
    def require(ok, reason):
        if not ok:
            raise ValueError(reason)

    lines = text.splitlines()
    require(lines and lines[-1] == 'RM_DONE' and lines.count('RM_DONE') == 1, '日志不完整或未正常退出')
    rows = [dict((k, int(v)) for k, v in (s.split('=') for s in line.split()[1:]))
            for line in lines if line.startswith('RM ')]
    require(rows and rows[0]['t_ms'] < 5000 and rows[-1]['t_ms'] >= seconds * 1000 - 500,
            '启动或末尾缺少采样')
    # 这是约 10 Hz 的诊断采样，不是相机帧率，也不是逐包丢帧统计。
    window = [r for r in rows if r['t_ms'] >= 5000]
    require(seconds > 5 and len(window) >= (seconds - 5) * 8 and window[0]['t_ms'] < 5500, '有效观察时间不足')
    for a, b in zip(window, window[1:]):
        require(0 < b['now_us'] - a['now_us'] <= 500000 and b['t_ms'] > a['t_ms'], '采样停顿或倒退')
    result = [f'{mode}: {len(window)} 个观察点']
    if mode in ('camera', 'both'):
        sessions = {r['cam_session'] for r in rows if r['cam_session'] >= 0}
        require(len(sessions) == 1, '相机未连接或发生重连')
    for prefix in (['cam', 'imu'] if mode == 'both' else ['cam'] if mode == 'camera' else ['imu']):
        rx, mapped, ticks = (prefix + k for k in ('_rx_us', '_map_us', '_ticks'))
        for r in window:
            require(r[rx] > 0 and 0 <= r['now_us'] - r[rx] < 100000, prefix + ' 断流或数据超过 100 ms')
            if prefix == 'imu':
                require(r['imu_v2'] == 1 and 0 <= r['imu_seq'] < 65536 and 0 <= r[ticks] < 2**32, '未收到 V2 姿态帧')
            else:
                require(r['cam_session'] > 0 and r['cam_frame'] >= 0, '相机元数据缺失')
        for a, b in zip(window, window[1:]):
            require(b[rx] > a[rx], prefix + ' 收包时间未推进')
            if prefix == 'cam':
                require(b[ticks] > a[ticks] > 0 and b['cam_frame'] != a['cam_frame'], '相机帧号或 tick 停滞/复位')
            else:
                for key, bits in [('imu_ticks', 32), ('imu_seq', 16)]:
                    require(0 < (b[key] - a[key]) % (1 << bits) < (1 << (bits - 1)), key + ' 停滞或逆跳')
        if mode != 'listen':
            require(all(r[mapped] > 0 for r in window), prefix + ' 缺少时钟映射')
            require(all(b[mapped] > a[mapped] for a, b in zip(window, window[1:])), prefix + ' 映射倒退')
            lag = sorted(r[rx] - r[mapped] for r in window)
            require(lag[0] >= 0 and lag[-1] < 100000, prefix + ' 估计时刻在未来或过旧，需复核')
            result.append(f'{prefix} lag_us min/median/p95/max={lag[0]}/{statistics.median(lag)}/{lag[(95*len(lag)-1)//100]}/{lag[-1]}')
    if mode in ('sync', 'both'):
        rtt = [r['rtt_us'] for r in window]
        require(min(rtt) > 0 and max(rtt) <= 20000, '无有效对时往返记录')
        result.append(f'RTT 中位数={statistics.median(rtt)} us')
    return '; '.join(result)
