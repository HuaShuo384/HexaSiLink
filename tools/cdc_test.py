#!/usr/bin/env python3
"""CDC 串口测试：找 COM 口、发数据测吞吐，并用 vendor 0x80 统计确认无丢包。

    python tools/cdc_test.py                    # 256 KiB，只测下行
    python tools/cdc_test.py --size 1048576     # 1 MiB
    python tools/cdc_test.py --echo             # 目标侧 TX-RX 短接，回环比对

--echo 需要把目标侧 USART 的 TX/RX 短起来（或在目标程序里回显），
此时会逐字节比对并检查 rx_drop/rx_lap 是否为 0。
依赖：pyserial（pip install pyserial）。
"""

import argparse
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import dap_usb

VID, PID = dap_usb.VID, dap_usb.PID


def find_port():
    from serial.tools import list_ports
    cands = [p for p in list_ports.comports() if p.vid == VID and p.pid == PID]
    if not cands:
        names = ", ".join("%s(%04X:%04X)" % (p.device, p.vid or 0, p.pid or 0)
                          for p in list_ports.comports())
        raise IOError("找不到探针 CDC 口（%04X:%04X）。当前串口：%s" % (VID, PID, names))
    return cands[0].device


def make_pattern(size):
    """xorshift32 生成的确定性图案，便于回环比对和定位错位。"""
    out = bytearray(size)
    x = 0x12345678
    for i in range(size):
        x ^= (x << 13) & 0xFFFFFFFF
        x ^= x >> 17
        x ^= (x << 5) & 0xFFFFFFFF
        out[i] = x & 0xFF
    return bytes(out)


def main(argv=None):
    ap = argparse.ArgumentParser(description="CDC 串口测试")
    ap.add_argument("--port", default=None, help="COM 口（默认按 VID:PID 自动找）")
    ap.add_argument("--baud", type=int, default=12000000,
                    help="默认 12 Mbps（固件上限）；接目标时改成目标 USART 波特率")
    ap.add_argument("--size", type=int, default=256 * 1024)
    ap.add_argument("--echo", action="store_true", help="回环比对（目标侧 TX-RX 短接）")
    ap.add_argument("--timeout", type=float, default=5.0, help="回环接收超时（秒）")
    args = ap.parse_args(argv)

    try:
        import serial
    except ImportError:
        print("缺少 pyserial：pip install pyserial")
        return 2

    try:
        port = args.port or find_port()
    except IOError as e:
        print(e)
        return 2

    try:
        dap = dap_usb.open_dap()
    except IOError as e:
        print("USB: %s" % e)
        return 2

    try:
        dap_usb.reset_cdc_stats(dap)
        base = dap_usb.read_cdc_stats(dap)

        print("port   : %s @ %d baud" % (port, args.baud))
        print("size   : %d B%s" % (args.size, "，回环比对" if args.echo else ""))
        print("rings  : rx %d B / tx %d B" % (base["rx_ring"], base["tx_ring"]))

        data = make_pattern(args.size)
        sp = serial.Serial(port, args.baud, timeout=0.2, write_timeout=5)
        sp.dtr = True
        sp.rts = True
        sp.reset_input_buffer()

        received = bytearray()
        stop = threading.Event()

        def reader():                       # 回环必须边写边读，否则 RX 环会溢出
            while not stop.is_set() and len(received) < len(data):
                chunk = sp.read(min(4096, len(data) - len(received)))
                if chunk:
                    received.extend(chunk)

        th = None
        if args.echo:
            th = threading.Thread(target=reader, daemon=True)
            th.start()

        t0 = time.perf_counter()
        for off in range(0, len(data), 4096):
            sp.write(data[off:off + 4096])
        sp.flush()
        # 写入耗时必须在**回环等待之前**取：以前这里把下面的 echo 超时也算进
        # "write"，短接线掉了的时候会把 1.3 MiB/s 报成 0.02 MiB/s，看起来
        # 像固件降速，其实是等了 10 s 回环超时。
        t_write = time.perf_counter()
        write_dt = max(t_write - t0, 1e-9)

        recv_dt = None
        if args.echo:
            deadline = time.perf_counter() + args.timeout
            while len(received) < len(data) and time.perf_counter() < deadline:
                time.sleep(0.005)
            recv_dt = max(time.perf_counter() - t0, 1e-9)
            stop.set()
            th.join(1.0)

        print("write  : %.2f MiB/s（%.3f s）"
              % (len(data) / write_dt / 1048576, write_dt))
        bad = 0
        if args.echo:
            bad = sum(1 for a, b in zip(data[:len(received)], received) if a != b)
            print("read   : %d / %d B（%.3f s，%.2f MiB/s），错字节 %d"
                  % (len(received), len(data), recv_dt,
                     len(received) / recv_dt / 1048576, bad))
            if len(received) < len(data):
                print("提示   : 回环只回来 %d / %d B —— 先确认 TXD 与 RXD 是短接的"
                      % (len(received), len(data)))
        sp.close()

        time.sleep(0.2)
        after = dap_usb.read_cdc_stats(dap)
        d_tx = after["tx_total"] - base["tx_total"]
        d_rx = after["rx_total"] - base["rx_total"]
        print("stats  : tx_total +%d, tx_drop +%d, tx_blocked +%d"
              % (d_tx, after["tx_drop"] - base["tx_drop"],
                 after["tx_blocked"] - base["tx_blocked"]))
        print("         rx_total +%d, rx_drop +%d, rx_lap +%d"
              % (d_rx, after["rx_drop"] - base["rx_drop"],
                 after["rx_lap"] - base["rx_lap"]))

        ok = (after["tx_drop"] == base["tx_drop"] and d_tx >= len(data))
        if args.echo:
            ok = ok and received == data and after["rx_drop"] == base["rx_drop"] \
                 and after["rx_lap"] == base["rx_lap"]
        elif d_rx == 0:
            print("提示   : 无回环，仅验证主机->目标方向；要验证接收请加 --echo")
        else:
            print("提示   : RX 计数有变化，未接目标时多为 RX 悬空噪声；回环请加 --echo")
        print("结果   : %s" % ("PASS" if ok else "FAIL"))
        return 0 if ok else 1
    except Exception as e:
        print("测试异常：%s" % e)
        return 1
    finally:
        dap.close()


if __name__ == "__main__":
    sys.exit(main())