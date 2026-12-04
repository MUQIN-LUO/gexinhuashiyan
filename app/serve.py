# -*- coding: utf-8 -*-
"""
共享头盔锁 · 电脑端后台服务
浏览器 <--HTTP--> 本脚本 <--串口--> HC-05 <--蓝牙--> STM32

用法：双击 run.bat 或  python serve.py
然后浏览器打开  http://127.0.0.1:8765
"""
import os
import sys
import io
import json
import time
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

HERE = os.path.dirname(os.path.abspath(__file__))

# 第三方库可能装在工程内的 _pylibs、上级 _pylibs、或系统 Python
for _cand in (os.path.join(HERE, '_pylibs'),
              os.path.join(HERE, '..', '_pylibs'),
              os.path.join(HERE, '..', '..', '_pylibs')):
    _cand = os.path.abspath(_cand)
    if os.path.isdir(_cand) and _cand not in sys.path:
        sys.path.insert(0, _cand)

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    print('[ERROR] 缺少 pyserial，请先运行:  pip install pyserial')
    raise

try:
    import qrcode
    _HAS_QR = True
except ImportError:
    _HAS_QR = False

HTTP_PORT = 8765
BAUD = 9600

STATE = {
    'ok': False,        # 串口是否已连上
    'port': None,       # 串口号
    'helmet': 0,        # 头盔身份已识别(RC522 锁存)
    'present': 0,       # 头盔在位(TCRT5000 实时)
    'locked': 1,        # 1=已锁 0=已开
    'uid': '',          # 最近卡号
    'log': '',          # 最近一行原始数据
    'updated': 0,       # 最近一次收到状态的时间戳
}
_SER = None
_SER_LOCK = threading.Lock()


# ----------------------------------------------------------------- 串口
HC05_MAC = '00260102C801'      # 已配对的 HC-05 蓝牙地址


def candidate_ports():
    """按优先级排列串口：HC-05 出向口 > 其它出向口 > 入向口"""
    items = []
    for p in list_ports.comports():
        hwid = (p.hwid or '').upper()
        dev = p.device
        if HC05_MAC.upper() in hwid:
            score = 0
        elif '&0002' in hwid:
            score = 1
        elif '&0000' in hwid:
            score = 9                      # 入向口，收不到数据
        else:
            score = 5
        items.append((score, dev, p.description or ''))
    items.sort()
    return [(d, desc) for _, d, desc in items]


def open_serial():
    """依次尝试串口，收到 STAT 行就认定是 HC-05"""
    global _SER, STATE

    for dev, desc in candidate_ports():
        try:
            s = serial.Serial(dev, BAUD, timeout=0.3)
        except Exception as e:
            if HC05_MAC.upper() in dev.upper() or 'COM12' in dev:
                print('[..] %s 打不开(%s) —— HC-05 可能没上电/未连接' % (dev, type(e).__name__))
            continue

        deadline = time.time() + 3.0
        buf = b''
        got = False
        while time.time() < deadline:
            try:
                buf += s.read(64)
            except Exception:
                break
            if b'STAT' in buf:
                got = True
                break
        if got:
            with _SER_LOCK:
                _SER = s
            STATE['port'] = dev
            print('[OK] 找到蓝牙串口: %s (%s)' % (dev, desc))
            return s

        s.close()
    return None


def reader_loop():
    """持续读串口，解析 STAT / CARD 行"""
    global _SER
    buf = b''
    last_try = 0
    while True:
        if _SER is None:
            # 每 3 秒重试一次，避免刷屏
            if time.time() - last_try > 3:
                last_try = time.time()
                print('[..] 正在查找蓝牙串口...')
                s = open_serial()
                if s is None:
                    STATE['ok'] = False
                    STATE['port'] = None
                    print('[!!] 还没连上 HC-05。请检查：')
                    print('     1) HC-05 是否已上电（模块 LED 应在闪）')
                    print('     2) Windows 设置 -> 蓝牙和设备 -> 找到 HC-05 -> 点「连接」')
                    print('     3) 是否还开着 HC-PC（它会占用蓝牙连接）')
                    continue
                _SER = s
                STATE['ok'] = True
                buf = b''
            else:
                time.sleep(0.5)
                continue

        try:
            chunk = _SER.read(128)
        except Exception:
            try:
                _SER.close()
            except Exception:
                pass
            _SER = None
            STATE['ok'] = False
            STATE['port'] = None
            continue

        if not chunk:
            continue
        buf += chunk
        while b'\n' in buf:
            line, buf = buf.split(b'\n', 1)
            text = line.decode('utf-8', 'replace').strip()
            if not text:
                continue
            STATE['log'] = text
            if text.startswith('STAT'):
                for part in text.split():
                    if part.startswith('H='):
                        STATE['helmet'] = 1 if part[2:] == '1' else 0
                    elif part.startswith('P='):
                        STATE['present'] = 1 if part[2:] == '1' else 0
                    elif part.startswith('L='):
                        STATE['locked'] = 1 if part[2:] == '1' else 0
                STATE['updated'] = time.time()
            elif text.startswith('CARD:'):
                STATE['uid'] = text[5:]
                STATE['updated'] = time.time()
            elif text.startswith('OK CLR'):
                STATE['helmet'] = 0


def send_cmd(ch):
    with _SER_LOCK:
        if _SER is None:
            return False
        try:
            _SER.write(ch.encode('ascii'))
            _SER.flush()
            return True
        except Exception:
            return False


# ----------------------------------------------------------------- HTTP
class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def _send(self, code, body, ctype='application/json; charset=utf-8'):
        if isinstance(body, str):
            body = body.encode('utf-8')
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        path = self.path.split('?')[0]
        if path in ('/', '/index.html'):
            p = os.path.join(HERE, 'index.html')
            try:
                with open(p, 'rb') as f:
                    self._send(200, f.read(), 'text/html; charset=utf-8')
            except FileNotFoundError:
                self._send(404, 'index.html not found', 'text/plain; charset=utf-8')
            return
        if path == '/api/status':
            out = dict(STATE)
            out['ips'] = local_ips()          # 实时地址，切网络后自动更新
            self._send(200, json.dumps(out, ensure_ascii=False))
            return

        if path == '/qr.png':
            if not _HAS_QR:
                self._send(404, 'no qrcode', 'text/plain; charset=utf-8')
                return
            q = parse_qs(urlparse(self.path).query)
            ip = (q.get('ip') or [None])[0]
            if not ip:
                ips = local_ips()
                ip = ips[0] if ips else '127.0.0.1'
            try:
                img = qrcode.make('http://%s:%d' % (ip, HTTP_PORT))
                buf = io.BytesIO()
                img.save(buf, format='PNG')
                self._send(200, buf.getvalue(), 'image/png')
            except Exception:
                self._send(500, 'qr error', 'text/plain; charset=utf-8')
            return
        self._send(404, '{}')

    def do_POST(self):
        if self.path.startswith('/api/cmd/'):
            ch = self.path.rsplit('/', 1)[-1][:1]
            if ch.upper() in ('U', 'L', 'C', 'T', 'A', '?'):
                ok = send_cmd(ch.upper())
                self._send(200, json.dumps({'ok': ok, 'cmd': ch.upper()}))
                return
            self._send(400, json.dumps({'ok': False, 'err': 'bad cmd'}))
            return
        self._send(404, '{}')


def local_ips():
    """列出所有可用于局域网访问的本机 IPv4 地址"""
    import socket
    ips = []
    try:
        host = socket.gethostname()
        for info in socket.getaddrinfo(host, None, socket.AF_INET):
            ip = info[4][0]
            if ip.startswith('127.') or ip.startswith('169.254.'):
                continue
            if ip not in ips:
                ips.append(ip)
    except Exception:
        pass

    # 再补充一个"默认出口"地址（可能拿到 PPPoE 的地址，所以只作补充）
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(('8.8.8.8', 80))
        ip = s.getsockname()[0]
        s.close()
        if not ip.startswith(('127.', '169.254.')) and ip not in ips:
            ips.append(ip)
    except Exception:
        pass

    return ips


def main():
    t = threading.Thread(target=reader_loop, daemon=True)
    t.start()

    srv = ThreadingHTTPServer(('0.0.0.0', HTTP_PORT), Handler)
    print('=' * 52)
    print('  共享头盔锁 · 控制面板已启动')
    print('  本机浏览器:  http://127.0.0.1:%d' % HTTP_PORT)
    for ip in local_ips():
        print('  手机浏览器:  http://%s:%d   (同一 WiFi)' % (ip, HTTP_PORT))
    print('  关闭窗口或按 Ctrl+C 停止')
    print('=' * 52)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
