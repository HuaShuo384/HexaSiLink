#!/usr/bin/env python3
"""JTAG 链路测试：TAP 复位、配置扫描链、逐 TAP 读 IDCODE。

    python tools/jtag_test.py                # 单 TAP，IR=4（Cortex-M）
    python tools/jtag_test.py --ir 4,5       # 双 TAP 链（如 STM32F103）
    python tools/jtag_test.py --ir 4,5 --index 0 --clock 1000000

只做 IDCODE 读取，不访问 DP/AP 寄存器。目标未上电时会报 DAP 错误。
链上的非 ARM TAP 用 ARM IDCODE 指令会读回 0；判定只看 --index 指定的 TAP。
"""

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import dap_usb

KNOWN_IDCODE = {
    0x3BA00477: "ARM Cortex-M3 JTAG-DP (r1)",
    0x4BA00477: "ARM JTAG-DP (r0p0)",
    0x6BA00477: "ARM JTAG-DP (v2)",
}


REQ_AP_READ = 0x0F                     # APnDP=1, RnW=1, A[3:2]=3 (DRW)
REQ_AP_CSW = 0x01
REQ_AP_TAR = 0x05
CSW_32BIT_INC = 0x23000052


def ap_write(d, req, value):
    return d.cmd([0x05, 0x00, 0x01, req] + list(value.to_bytes(4, "little")))


def block_read(d, idx, nwords):
    return d.cmd([0x06, idx, nwords & 0xFF, nwords >> 8, REQ_AP_READ],
                 min_len=4 + 4 * nwords, timeout=5000)


def bench_read(d, tap, args):
    pkt = d.info(0x08)
    pkt = int.from_bytes(pkt, "little") if pkt else 512
    chunk = (pkt - 5) // 4
    nwords = args.block // 4

    d.cmd([0x05, tap, 0x01, 0x04, 0xB2, 0x00, 0x00, 0x50])   # 上电 + 清粘滞
    ap_write(d, REQ_AP_CSW, CSW_32BIT_INC)

    times = []
    for rnd in range(args.rounds):
        ap_write(d, REQ_AP_TAR, args.addr)
        t0 = time.perf_counter()
        for off in range(0, nwords, chunk):
            n = min(chunk, nwords - off)
            r = block_read(d, tap, n)
            if r[3] != 0x01 or (r[1] | (r[2] << 8)) != n:
                print("bench  : 第 %d 轮读失败（ack=0x%02X）" % (rnd, r[3]))
                return 1
        times.append(time.perf_counter() - t0)

    b = args.block
    print("bench  : %d 轮 × %d B，地址 0x%08X，块命令 %d 字"
          % (args.rounds, b, args.addr, chunk))
    print("read   : 平均 %.1f KiB/s（最快 %.1f / 最慢 %.1f）"
          % (b * args.rounds / sum(times) / 1024,
             b / min(times) / 1024, b / max(times) / 1024))
    return 0


def plausible(idcode):
    """IEEE 1149.1 IDCODE：LSB=1，厂商域（bit1..11）不能全 1，且不能全 0/全 1。

    无目标时 TDO 悬空常读回 0xFFFFFFFF 或 0x01FFFFFF 这类全 1/假值。
    """
    if idcode in (0x00000000, 0xFFFFFFFF):
        return False
    if (idcode & 0x1) == 0:
        return False
    if (idcode >> 1) & 0x7FF == 0x7FF:
        return False
    return True


def main(argv=None):
    ap = argparse.ArgumentParser(description="JTAG 链路测试")
    ap.add_argument("--ir", default="4", help="各 TAP 的 IR 长度，逗号分隔（默认 4）")
    ap.add_argument("--clock", type=int, default=1000000, help="TCK 请求频率（Hz）")
    ap.add_argument("--index", type=int, default=0, help="用于判定 PASS/FAIL 的 TAP 序号")
    ap.add_argument("--bench", action="store_true", help="链路通过后跑 AP 块读吞吐")
    ap.add_argument("--rounds", type=int, default=50)
    ap.add_argument("--block", type=int, default=1024, help="每轮字节数（4 的倍数，≤4000）")
    ap.add_argument("--addr", type=lambda s: int(s, 0), default=0x20000000,
                    help="目标 RAM 地址（默认 0x20000000，只读）")
    args = ap.parse_args(argv)

    try:
        ir = [int(x, 0) for x in args.ir.split(",")]
    except ValueError:
        print("--ir 格式错误：%s" % args.ir)
        return 2
    if not 1 <= len(ir) <= 16 or any(not 1 <= x <= 255 for x in ir):
        print("--ir 取值范围：1~16 个 TAP，每个 IR 1~255 位")
        return 2

    try:
        d = dap_usb.open_dap()
    except IOError as e:
        print("USB: %s" % e)
        return 2

    try:
        print("vendor : %s" % d.info(0x01).decode(errors="replace"))
        print("firmware: %s" % d.info(0x09).decode(errors="replace"))
        print("clock  : %d Hz" % args.clock)
        print("chain  : %d TAP, IR=%s" % (len(ir), ir))

        port = d.cmd([0x02, 0x02])[1]
        print("connect: 0x%02X %s" % (port, "JTAG" if port == 0x02 else "失败"))
        if port != 0x02:
            return 1

        d.cmd([0x11] + list(args.clock.to_bytes(4, "little")))
        d.cmd([0x12, 5, 0x1F])                  # TMS 连续 5 个 1 -> Test-Logic-Reset
        d.cmd([0x12, 1, 0x00])                  # TMS=0 -> Run-Test/Idle

        r = d.cmd([0x15, len(ir)] + ir)
        if r[1] != dap_usb.DAP_OK:
            print("配置扫描链失败（0x%02X）" % r[1])
            return 1

        if not 0 <= args.index < len(ir):
            print("--index 越界（链上 %d 个 TAP）" % len(ir))
            return 2

        ok = False
        for idx in range(len(ir)):
            r = d.cmd([0x16, idx])
            if r[1] != dap_usb.DAP_OK or len(r) < 6:
                print("TAP %d  : IDCODE 读取失败（status=0x%02X）" % (idx, r[1]))
                continue
            idcode = int.from_bytes(r[2:6], "little")
            good = plausible(idcode)
            if idx == args.index:
                ok = good
            print("TAP %d  : 0x%08X %s"
                  % (idx, idcode,
                     KNOWN_IDCODE.get(idcode, "(未知器件)" if good
                                      else "(非 ARM TAP / 无效 IDCODE)")))

        print("结果   : %s" % ("PASS" if ok else "FAIL（检查目标供电/TCK/TMS/TDI/TDO/GND）"))
        if ok and args.bench:
            return bench_read(d, args.index, args)
        return 0 if ok else 1
    except Exception as e:
        print("测试异常：%s" % e)
        return 1
    finally:
        d.close()


if __name__ == "__main__":
    sys.exit(main())