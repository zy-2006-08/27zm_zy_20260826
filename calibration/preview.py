"""小电脑端：在 build/ 里启动，通过 SSH 本地转发预览。"""
import argparse
import fcntl
import json
import os
from pathlib import Path
import re
import secrets
import signal
import subprocess
import tempfile
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from threading import Lock


def snapshot(args):
    text = args.config.read_text(encoding='utf-8')
    # 只替换本项目配置里明确、唯一的顶层设备字段，不改原文件或解析整个 YAML。
    for key, value in [('camera_sn', args.sn), ('com_port', args.serial)]:
        if value:
            text, n = re.subn(rf'^{key}:.*$', f'{key}: "{value}"', text, flags=re.M)
            if n != 1:
                raise ValueError(f'配置中需要恰好一个 {key}')
    return text


class Preview(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass  # 不把一次性入口写进终端访问日志

    def reply(self, code, data, mime='application/json', headers=()):
        if not isinstance(data, bytes):
            data = json.dumps(data, ensure_ascii=False).encode()
        self.send_response(code)
        self.send_header('Content-Type', mime + ('; charset=utf-8' if mime != 'image/jpeg' else ''))
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Referrer-Policy', 'no-referrer')
        self.send_header('X-Frame-Options', 'DENY')
        self.send_header('Content-Security-Policy', "default-src 'self'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; img-src 'self' blob: data:; frame-ancestors 'none'")
        for name, value in headers:
            self.send_header(name, value)
        self.end_headers()
        self.wfile.write(data)

    def authorized(self):
        return (self.headers.get('Host') == self.server.host and
                self.server.cookie in self.headers.get('Cookie', '').split('; '))

    def status(self):
        s = self.server
        path = s.folder / 'status.json'
        try:
            with path.open(encoding='utf-8') as f:
                data = json.load(f)
                age = time.time() - os.fstat(f.fileno()).st_mtime
        except FileNotFoundError:
            data, age = {'message': '等待第一帧，请检查小电脑终端。'}, float('inf')
        data.update(online=s.worker.poll() is None, stale=not 0 <= age < 2,
                    pending=(s.folder / 'command').exists(), demo=s.mode == 'demo')
        return data

    def do_GET(self):
        s = self.server
        if self.headers.get('Host') == s.host and self.path == '/' + s.token:
            return self.reply(303, b'', headers=[('Location', '/'), ('Set-Cookie', s.cookie + '; HttpOnly; SameSite=Strict; Path=/')])
        if not self.authorized():
            return self.reply(403, {'message': '请打开终端打印的完整链接'})
        if self.path == '/':
            return self.reply(200, Path(__file__).with_name('preview.html').read_bytes(), 'text/html')
        if self.path == '/status':
            s.last_seen = time.monotonic()
            return self.reply(200, self.status())
        if self.path.partition('?')[0] == '/preview.jpg':
            try:
                return self.reply(200, (s.folder / 'preview.jpg').read_bytes(), 'image/jpeg')
            except FileNotFoundError:
                pass
        self.reply(404, {})

    def do_POST(self):
        s = self.server
        if (not self.authorized() or self.path != '/action' or self.headers.get('Origin') != 'http://' + s.host
                or self.headers.get('X-Preview') != '1' or self.headers.get_content_type() != 'application/json'):
            return self.reply(403, {'message': '请求来源不正确'})
        try:
            size = int(self.headers.get('Content-Length', '0'))
            if not 0 < size <= 128:
                raise ValueError
            action = json.loads(self.rfile.read(size))['action']
            if action not in ('save', 'holdout', 'solve', 'quit'):
                raise ValueError
        except (ValueError, TypeError, KeyError):
            return self.reply(400, {'message': '未知操作'})
        with s.lock:
            state = self.status()
            if state['pending'] or not state['online']:
                return self.reply(409, {'message': '采集程序忙或已退出'})
            if action != 'quit' and (s.mode != 'handeye' or state['stale'] or
                                     not state.get('can_solve' if action == 'solve' else 'ready')):
                return self.reply(409, {'message': '当前模式、画面或样本还不满足条件'})
            temp = s.folder / 'command.tmp'
            temp.write_text(action, encoding='ascii')
            temp.replace(s.folder / 'command')
        self.reply(202, {'message': '操作已提交，等待小电脑确认'})


def serve(server, mode, root):
    server.mode, server.folder = mode, root / 'frames'
    server.host = '127.0.0.1:' + str(server.server_port)
    server.token = secrets.token_urlsafe(24)
    server.cookie = 'rm_preview=' + secrets.token_urlsafe(24)
    server.timeout, server.lock = 0.25, Lock()
    with subprocess.Popen(['./calibrate_input', '--preview-worker', mode, server.folder]) as worker:
        server.worker = worker
        try:
            print(f'本轮目录：{root}\nMac 打开：http://{server.host}/{server.token}', flush=True)
            server.last_seen = time.monotonic()
            while worker.poll() is None:
                server.handle_request()
                if time.monotonic() - server.last_seen > 120:
                    raise SystemExit('超过两分钟没有预览连接，释放设备')
            return worker.returncode
        finally:
            if worker.poll() is None:
                worker.terminate()
                try:
                    worker.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    worker.kill()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['demo', 'camera', 'handeye'])
    parser.add_argument('--config', type=Path, default=Path('../configs/calibration.yaml'))
    parser.add_argument('--sn')
    parser.add_argument('--serial')
    parser.add_argument('--port', type=int, default=8080)
    args = parser.parse_args()
    if args.mode != 'demo' and not re.fullmatch(r'[A-Za-z0-9_.-]+', args.sn or ''):
        parser.error('连接相机必须明确指定 --sn 序列号')
    if args.mode == 'handeye':
        if not re.fullmatch(r'/dev/(?:serial/by-id/|tty)[A-Za-z0-9_.:+-]+', args.serial or '') or not Path(args.serial).is_char_device():
            parser.error('手眼标定必须指定实际的 --serial /dev/serial/by-id/...')
    elif args.serial or (args.mode == 'demo' and args.sn):
        parser.error('此模式不需要这些设备参数')
    if not 1024 <= args.port <= 65535:
        parser.error('端口范围 1024～65535')
    os.umask(0o077)
    if args.mode != 'demo':
        lock = (Path.home() / '.rm-time-check.lock').open('a')
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            parser.error('另一项检查正在运行')
        programs = 'rb_auto_aim_deb|rm_time_check|rm_shadow|rm_board|test_simple|capture|hik_grab|camera_tuning|detect_test|calibrate_input|GxViewer|MVS'
        if subprocess.run(['pgrep', '-x', programs]).returncode != 1:
            parser.error('相机可能正被占用，请先确认并退出原程序')
        if args.serial and subprocess.run(['fuser', args.serial]).returncode != 1:
            parser.error('串口可能正被占用')
    text = snapshot(args)
    with ThreadingHTTPServer(('127.0.0.1', args.port), Preview) as server:
        parent = Path('../assets/preview').resolve()
        parent.mkdir(parents=True, exist_ok=True)
        root = Path(tempfile.mkdtemp(prefix=time.strftime('%Y%m%d-%H%M%S-'), dir=parent))
        (root / 'input.yaml').write_text(text, encoding='utf-8')
        return serve(server, args.mode, root)


if __name__ == '__main__':
    def stop(*_):
        raise SystemExit(130)
    for sig in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
        signal.signal(sig, stop)
    raise SystemExit(main())
