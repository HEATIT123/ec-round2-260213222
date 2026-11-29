#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
舵机标定工具（串口交互）
========================
配合固件 APP_TUNE_MODE=1 使用。

用法：双击桌面「舵机调参.bat」，或在此目录运行：
    python servo_tune.py
"""

import io
import sys
import time

try:
    import serial
except ImportError:
    print("缺少 pyserial，请先安装：pip install pyserial")
    input("按回车退出...")
    sys.exit(1)

# Windows 控制台中文输出
if sys.platform == "win32":
    try:
        sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding="utf-8", errors="replace")
        sys.stderr = io.TextIOWrapper(sys.stderr.buffer, encoding="utf-8", errors="replace")
    except Exception:
        pass

PORT = "COM4"
BAUD = 115200

JOINT_NAMES = ["夹爪", "小臂", "大臂", "底座"]


def find_port(preferred=PORT):
    """优先用 COM4，找不到就扫描可用串口"""
    import serial.tools.list_ports
    ports = [p.device for p in serial.tools.list_ports.comports()]
    if preferred in ports:
        return preferred
    if ports:
        return ports[0]
    return None


class Tuner:
    def __init__(self, port):
        self.ser = serial.Serial(port, BAUD, timeout=0.5)
        time.sleep(0.3)
        self.ser.reset_input_buffer()
        self.cur_ch = 0

    def send(self, cmd, wait=0.6):
        self.ser.reset_input_buffer()
        self.ser.write((cmd + "\r\n").encode("ascii"))
        self.ser.flush()
        time.sleep(wait)
        data = self.ser.read(2048)
        text = data.decode("utf-8", "replace")
        # 去掉回显行
        lines = [l for l in text.splitlines() if l.strip() and l.strip() != cmd]
        return "\n".join(lines)

    def set_pulse(self, ch, us):
        return self.send("%d %d" % (ch, us), wait=0.4)

    def get_pulse(self, ch):
        """读取某通道当前脉宽"""
        text = self.send("p")
        for line in text.splitlines():
            line = line.strip()
            if line.startswith("CH%d =" % ch):
                try:
                    return int(line.split("=")[1].replace("us", "").strip())
                except (IndexError, ValueError):
                    return None
        return None

    def set_pulse_rel(self, ch, delta):
        """相对调整脉宽"""
        cur = self.get_pulse(ch)
        if cur is None:
            return "  ❌ 读不到当前脉宽"
        target = cur + delta
        if target < 500 or target > 2500:
            target = 500 if target < 500 else 2500
        return self.set_pulse(ch, target)

    def close(self):
        self.ser.close()


def show_help():
    print("""
命令说明
--------
  p                打印四路当前脉宽
  <通道> <脉宽>    设定，例：0 1600 / 2 1500
  <通道>           切换当前通道，例：ch 2 或直接 2
  + / -            当前通道脉宽 +10 / -10 us
  ++ / --          当前通道脉宽 +50 / -50 us
  scan             当前通道从 1500 慢速升到 2500（找上限）
  scandown         当前通道从 1500 慢速降到 500（找下限）
  center           当前通道回中位 1500
  all 1500         四路全部设成指定脉宽
  q                退出

标定流程
--------
  1. 选通道：        2
  2. 找上限：        scan      （臂停住不动时记下屏幕上的数值）
  3. 找下限：        center 然后 scandown
  4. 四路都做完后把数值记下来
""")


def scan(t, ch, direction, step_size=30, interval=0.22):
    """扫掠，每隔一段打印当前值

    step_size : 每步脉宽增量（us），越小越精细
    interval  : 每步停留时间（秒），越小越快
    """
    name = JOINT_NAMES[ch] if 0 <= ch < 4 else "?"
    start = 1500
    end = 2500 if direction > 0 else 500
    step = step_size if direction > 0 else -step_size

    total_steps = abs(end - start) // step_size
    est = total_steps * interval

    print("\n  CH%d（%s）：%d -> %d us，每步 %d us，间隔 %.2f s"
          % (ch, name, start, end, step_size, interval))
    print("  预计 %.1f 秒扫完" % est)
    print("  ⚠ 顶住时【立刻 Ctrl+C】，再按计算的安全值减/加余量\n")

    us = start
    last_sent = us
    try:
        while (direction > 0 and us <= end) or (direction < 0 and us >= end):
            t.set_pulse(ch, us)
            print("    CH%d = %4d us   [%.0f%%]" % (ch, us, abs(us - start) * 100.0 / abs(end - start)),
                  end="\r", flush=True)
            time.sleep(interval)
            last_sent = us
            us += step
    except KeyboardInterrupt:
        print("\n\n  已中断。最后发送值：CH%d = %d us" % (ch, last_sent))
        if direction > 0:
            print("  安全上限建议 = %d - %d = %d us" % (last_sent, step_size * 2, last_sent - step_size * 2))
        else:
            print("  安全下限建议 = %d + %d = %d us" % (last_sent, step_size * 2, last_sent + step_size * 2))
        print()
        return

    print("\n\n  扫描完成，终点 %d us" % end)


def main():
    port = find_port()
    if not port:
        print("❌ 没有找到串口设备，请确认 CH340 已插好")
        input("按回车退出...")
        return

    print("=" * 60)
    print("  舵机标定工具   串口：%s" % port)
    print("=" * 60)

    try:
        t = Tuner(port)
    except Exception as e:
        print("❌ 打开串口失败：%s" % e)
        input("按回车退出...")
        return

    # 先确认通信
    r = t.send("p")
    if "CH0" not in r:
        print("⚠ 板子没有响应。检查：")
        print("   1. BOOT0 跳线帽是否在左格（GND）并已按 RESET")
        print("   2. 固件是否为 APP_TUNE_MODE=1")
        print("   收到内容：%r" % r[:200])
        input("按回车退出...")
        t.close()
        return

    print("\n✅ 通信正常：\n" + r + "\n")
    show_help()

    while True:
        try:
            line = input("CH%d(%s)> " % (t.cur_ch, JOINT_NAMES[t.cur_ch])).strip()
        except (EOFError, KeyboardInterrupt):
            break

        if not line:
            continue

        low = line.lower()

        if low in ("q", "quit", "exit"):
            break

        if low == "help" or low == "?":
            show_help()
            continue

        if low == "p":
            print(t.send("p"))
            continue

        if low.startswith("scan"):
            parts_s = line.split()
            step = 30
            itv = 0.22
            if len(parts_s) >= 2:
                try:
                    step = int(parts_s[1])
                except ValueError:
                    pass
            if len(parts_s) >= 3:
                try:
                    itv = float(parts_s[2])
                except ValueError:
                    pass
            if low.startswith("scandown"):
                scan(t, t.cur_ch, -1, step, itv)
            else:
                scan(t, t.cur_ch, +1, step, itv)
            continue

        if low == "center":
            print(t.set_pulse(t.cur_ch, 1500))
            continue

        if low == "+":
            print(t.set_pulse_rel(t.cur_ch, 10))
            continue

        if low == "-":
            print(t.set_pulse_rel(t.cur_ch, -10))
            continue

        if low == "++":
            print(t.set_pulse_rel(t.cur_ch, 50))
            continue

        if low == "--":
            print(t.set_pulse_rel(t.cur_ch, -50))
            continue

        parts = line.split()

        # 单数字 = 切换通道
        if len(parts) == 1 and parts[0].isdigit() and int(parts[0]) < 4:
            t.cur_ch = int(parts[0])
            print("  → 当前通道 CH%d（%s）" % (t.cur_ch, JOINT_NAMES[t.cur_ch]))
            continue

        # all <us>
        if low.startswith("all "):
            try:
                us = int(parts[1])
            except (IndexError, ValueError):
                print("  格式：all 1500")
                continue
            for ch in range(4):
                t.set_pulse(ch, us)
            print(t.send("p"))
            continue

        # <ch> <us>
        if len(parts) == 2 and parts[0].isdigit() and parts[1].lstrip("-").isdigit():
            ch = int(parts[0])
            us = int(parts[1])
            if ch > 3:
                print("  通道只能是 0~3")
                continue
            t.cur_ch = ch
            print(t.set_pulse(ch, us))
            continue

        print("  无法识别的命令，输入 help 查看说明")

    t.close()
    print("\n已退出。")


def main_wrapper():
    try:
        main()
    except Exception as e:
        print("\n❌ 出错：%s" % e)
    input("按回车关闭窗口...")


if __name__ == "__main__":
    main_wrapper()
