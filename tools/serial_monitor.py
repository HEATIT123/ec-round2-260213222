#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
串口监视窗口（录视频用）
========================
自动扫描串口，打开后持续显示收到的数据。
按 Ctrl+C 退出。
"""

import io
import sys
import time

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("缺少 pyserial")
    input("按回车退出...")
    sys.exit(1)

if sys.platform == "win32":
    try:
        sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding="utf-8", errors="replace")
        sys.stderr = io.TextIOWrapper(sys.stderr.buffer, encoding="utf-8", errors="replace")
    except Exception:
        pass


def main():
    ports = [p.device for p in serial.tools.list_ports.comports()]
    print("=" * 60)
    print("  串口监视窗口")
    print("=" * 60)
    print()
    print("  检测到的串口:")
    for p in ports:
        print("    " + p)
    print()

    if not ports:
        print("  ❌ 没有检测到任何串口")
        input("按回车退出...")
        return

    # 优先选 CH340（COM4），否则用第一个
    target = ports[0]
    for p in ports:
        if p.upper() == "COM4":
            target = p
            break

    # 依次尝试打开
    ser = None
    for p in [target] + [x for x in ports if x != target]:
        try:
            ser = serial.Serial(p, 115200, timeout=0.2)
            target = p
            break
        except Exception:
            continue

    if ser is None:
        print("  ❌ 所有串口都打不开（可能被占用）")
        input("按回车退出...")
        return

    print(f"  ✅ 已打开 {target} @ 115200")
    print()
    print("  ── 现在按一下板子的 RESET，日志会显示在下面 ──")
    print("  （按 Ctrl+C 退出）")
    print()
    print("-" * 60)

    ser.reset_input_buffer()

    try:
        buf = ""
        while True:
            data = ser.read(256)
            if not data:
                continue

            text = data.decode("utf-8", "replace")
            buf += text

            while "\n" in buf:
                line, buf = buf.split("\n", 1)
                line = line.rstrip("\r")
                if line.strip():
                    print("  " + line)
                    sys.stdout.flush()

    except KeyboardInterrupt:
        print()
        print("-" * 60)
        print("  已停止")
    finally:
        ser.close()

    input("按回车关闭窗口...")


if __name__ == "__main__":
    try:
        main()
    except Exception as e:
        print(f"\n❌ 出错: {e}")
        input("按回车关闭窗口...")
