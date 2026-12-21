"""在 Linux build/ 下运行；只使用合成棋盘，无相机、无串口。"""
import http.client
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import time
from urllib.parse import urlsplit


with tempfile.TemporaryDirectory() as tmp:
    build = Path(tmp) / 'build'
    build.mkdir()
    (build / 'calibrate_input').symlink_to(Path('calibrate_input').resolve(strict=True))
    config = Path('../configs/calibration.yaml').resolve(strict=True)
    original = config.read_bytes()
    cmd = [sys.executable, '-B', str(Path('../calibration/preview.py').resolve()), 'demo',
           '--config', str(config), '--port', '18080']
    with subprocess.Popen(cmd, cwd=build, stdout=subprocess.PIPE, text=True) as worker:
        try:
            root = Path(worker.stdout.readline().strip().split('：', 1)[1])
            link = urlsplit(worker.stdout.readline().strip().split('：', 1)[1])
            assert link.hostname == '127.0.0.1' and link.port == 18080
            headers = {}

            def request(path, code, action=None):
                conn = http.client.HTTPConnection(link.netloc, timeout=3)
                body = json.dumps({'action': action}) if action else None
                conn.request('POST' if action else 'GET', path, body, headers)
                reply = conn.getresponse()
                data = reply.read()
                conn.close()
                assert reply.status == code, (path, reply.status, data[:100])
                if code == 303:
                    headers['Cookie'] = reply.getheader('Set-Cookie').split(';')[0]
                return data

            request('/status', 403)
            request(link.path, 303)
            assert b'<script' in request('/', 200)
            request('/input.yaml', 404)
            for _ in range(150):
                state = json.loads(request('/status', 200))
                if not state['stale'] and state.get('frame', 0) > 1:
                    break
                time.sleep(0.1)
            assert state['demo'] and state['online'] and not state['stale'] and not state['ready'], state
            assert state['corners'] == state['expected'] > 0 and state['yaw'] is None, state
            assert request('/preview.jpg?f=1', 200).startswith(b'\xff\xd8')
            request('/action', 403, 'quit')
            headers.update({'Content-Type': 'application/json', 'Origin': 'http://' + link.netloc, 'X-Preview': '1'})
            request('/action', 400, 'bad')
            for action in ('save', 'holdout', 'solve'):
                request('/action', 409, action)
            request('/action', 202, 'quit')
            assert worker.wait(timeout=5) == 0
            assert config.read_bytes() == original == (root / 'input.yaml').read_bytes()
            assert not list(root.rglob('*.png'))
            print('PASS: demo HTTP, JPEG,', state['corners'], 'corners, no pose/saves, quit')
        finally:
            if worker.poll() is None:
                worker.terminate()
