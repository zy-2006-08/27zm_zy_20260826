"""海康 MV-CS016-10UC 的独立采集测试；不打开串口，不保存图片或相机用户集。"""
import argparse
import ctypes
import fcntl
import json
import math
from pathlib import Path
import re
import signal
import subprocess
import time


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def ok(rc):
    require(rc == 0, f'MVS error {rc:#x}')


def check_usb(sn):
    devices = [p for p in Path('/sys/bus/usb/devices').glob('*/product')
               if p.read_text().strip() == 'MV-CS016-10UC']
    require(len(devices) == 1, '未找到唯一的 MV-CS016-10UC')
    root = devices[0].parent
    def read(key):
        return (root / key).read_text().strip()
    require(read('serial') == sn and read('idVendor') == '2bdf' and read('idProduct') == '0001', '相机不匹配')
    dev = f"/dev/bus/usb/{int(read('busnum')):03}/{int(read('devnum')):03}"
    require(Path(dev).is_char_device() and subprocess.run(['fuser', '-s', dev]).returncode == 1, '设备占用或不可见')
    return int(read('speed'))


def settings(cam, sdk):
    result = {}
    for kind, names, cls, attr in (
            ('BoolValue', 'AcquisitionFrameRateEnable', ctypes.c_bool, 'value'),
            ('FloatValue', 'AcquisitionFrameRate ResultingFrameRate ExposureTime Gain', sdk.MVCC_FLOATVALUE, 'fCurValue'),
            ('EnumValue', 'TriggerMode AcquisitionMode ExposureAuto GainAuto PixelFormat', sdk.MVCC_ENUMVALUE, 'nCurValue'),
            ('IntValueEx', 'Width Height', sdk.MVCC_INTVALUE_EX, 'nCurValue')):
        for name in names.split():
            value = cls()
            ok(getattr(cam, 'MV_CC_Get' + kind)(name, value))
            result[name] = getattr(value, attr)
    return result


def verify(original, current, target):
    require(abs(current['AcquisitionFrameRate'] - target) < 0.05, '帧率写入后读回不符')
    for key, value in original.items():
        if key not in ('AcquisitionFrameRate', 'ResultingFrameRate'):
            require(current[key] == value, key + ' 发生变化')


def summarize(rows, fps):
    dt, ticks = [], []
    missing = 0
    for a, b in zip(rows, rows[1:]):
        step = (b[1] - a[1]) % 2**32
        require(0 < step < 2**31 and b[0] > a[0] and b[2] > a[2] > 0, '帧号或时间戳异常')
        missing += step - 1
        dt.append((b[0] - a[0]) / 1e6)
        ticks.append(b[2] - a[2])
    require(len(dt) > 1, '帧数不足')
    seconds = (rows[-1][0] - rows[0][0]) / 1e9
    require(seconds >= 10, '采集时长不足')
    rate = len(dt) / seconds
    p95 = sorted(dt)[math.ceil(0.95 * len(dt)) - 1]
    stable = (not missing and abs(rate / fps - 1) <= .02 and p95 <= 1500 / fps
              and max(dt) <= 2 * 1000 / fps and max(ticks) <= 1.5 * sorted(ticks)[len(ticks)//2])
    return dict(target=fps, frames=len(rows), seconds=round(seconds, 4), received_fps=round(rate, 3),
                missing=missing, p95_ms=round(p95, 3), max_ms=round(max(dt), 3),
                tick_min=min(ticks), tick_max=max(ticks), stable=stable)


def capture(cam, sdk, fps):
    rows = []
    frame = sdk.MV_FRAME_OUT()
    ok(cam.MV_CC_StartGrabbing())
    try:
        warm = time.monotonic_ns() + 1_000_000_000
        while not rows or rows[-1][0] - rows[0][0] < 10_000_000_000:
            ok(cam.MV_CC_GetImageBuffer(frame, 500))
            try:
                now = time.monotonic_ns()
                f = frame.stFrameInfo
                require(frame.pBufAddr and f.nWidth == 1440 and f.nHeight == 1080 and
                        f.enPixelType == sdk.PixelType_Gvsp_BayerRG8 and f.nFrameLen >= 1440*1080
                        and f.nLostPacket == 0, '帧格式异常、残帧或报告丢包')
                if now >= warm:
                    rows.append((now, f.nFrameNum, (f.nDevTimeStampHigh << 32) | f.nDevTimeStampLow))
            finally:
                ok(cam.MV_CC_FreeImageBuffer(frame))
    finally:
        ok(cam.MV_CC_StopGrabbing())
    return summarize(rows, fps)


def sweep(cam, sdk, original):
    require(original['AcquisitionFrameRateEnable'] and original['AcquisitionFrameRate'] == 30
            and original['AcquisitionMode'] == 2 and original['TriggerMode'] == 0
            and original['ExposureAuto'] == original['GainAuto'] == 0
            and original['Width'] == 1440 and original['Height'] == 1080
            and original['PixelFormat'] == sdk.PixelType_Gvsp_BayerRG8, '不是预期的 30 FPS 连续采集基线')
    changed = False
    try:
        for fps in (30, 60, 90, 120):
            if fps != 30:
                changed = True
                ok(cam.MV_CC_SetFloatValue('AcquisitionFrameRate', fps))
            current = settings(cam, sdk)
            verify(original, current, fps)
            data = capture(cam, sdk, fps)
            verify(original, settings(cam, sdk), fps)
            print('FPS', json.dumps(dict(data, resulting=current['ResultingFrameRate'])), flush=True)
            require(data['stable'], '本档未通过，不再升档')
    finally:
        if changed:
            ok(cam.MV_CC_SetFloatValue('AcquisitionFrameRate', original['AcquisitionFrameRate']))
        restored = settings(cam, sdk)
        verify(original, restored, 30)
        print('RESTORED', json.dumps(restored), flush=True)


def device(args):
    import MvCameraControl_class as sdk
    ok(sdk.MvCamera.MV_CC_Initialize())
    try:
        devices = sdk.MV_CC_DEVICE_INFO_LIST()
        ok(sdk.MvCamera.MV_CC_EnumDevices(sdk.MV_USB_DEVICE, devices))
        require(devices.nDeviceNum == 1, '要求只连接一台海康 USB 相机')
        info = devices.pDeviceInfo[0].contents
        usb = info.SpecialInfo.stUsb3VInfo
        require(bytes(usb.chSerialNumber).split(b'\0')[0] == args.sn.encode('ascii') and
                bytes(usb.chModelName).split(b'\0')[0] == b'MV-CS016-10UC', 'SDK 相机不匹配')
        cam = sdk.MvCamera()
        ok(cam.MV_CC_CreateHandleWithoutLog(info))
        try:
            ok(cam.MV_CC_OpenDevice(sdk.MV_ACCESS_Exclusive, 0))
            try:
                original = settings(cam, sdk)
                print('ORIGINAL', json.dumps(original), flush=True)
                if args.sweep:
                    sweep(cam, sdk, original)
            finally:
                ok(cam.MV_CC_CloseDevice())
        finally:
            ok(cam.MV_CC_DestroyHandle())
    finally:
        ok(sdk.MvCamera.MV_CC_Finalize())


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--sn', required=True)
    p.add_argument('--sweep', action='store_true', help='明确授权临时改帧率并采集；默认只读')
    args = p.parse_args()
    require(re.fullmatch(r'[A-Za-z0-9_.-]+', args.sn), '无效相机编号')
    def interrupted(sig, frame):
        raise InterruptedError(sig)
    for sig in (signal.SIGHUP, signal.SIGTERM):
        signal.signal(sig, interrupted)
    with (Path.home() / '.rm-time-check.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        speed = check_usb(args.sn)
        print('USB_Mbps', speed, flush=True)
        require(not args.sweep or speed >= 5000, '先检查 USB 3 连接')
        device(args)
        require(check_usb(args.sn) == speed, '设备连接有变化')
    print('FPS_DONE', flush=True)


if __name__ == '__main__':
    main()
