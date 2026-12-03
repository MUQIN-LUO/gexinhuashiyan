# -*- coding: utf-8 -*-
"""探测所有串口：哪个能打开、能收到什么"""
import os, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, '..', '_pylibs')))
import serial
from serial.tools import list_ports

print('=== 系统串口列表 ===')
for p in list_ports.comports():
    print('  %-6s | %-28s | %s' % (p.device, p.description, p.hwid))
print()

for p in list_ports.comports():
    dev = p.device
    print('=== 尝试 %s (%s)' % (dev, p.description))
    try:
        s = serial.Serial(dev, 9600, timeout=0.3)
    except Exception as e:
        print('    打开失败:', e)
        print()
        continue
    print('    打开成功，监听 4 秒...')
    buf = b''
    t0 = time.time()
    while time.time() - t0 < 4:
        try:
            d = s.read(128)
        except Exception as e:
            print('    读取出错:', e)
            break
        if d:
            buf += d
    s.close()
    if buf:
        print('    收到 %d 字节: %r' % (len(buf), buf[:200]))
    else:
        print('    4 秒内没有收到任何数据')
    print()
