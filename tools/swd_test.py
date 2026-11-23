#!/usr/bin/env python3
"""SWD 链路测试：连接、线复位、读 IDCODE、清粘滞错误、读 CTRL/STAT。

    python tools/swd_test.py                 # 1 MHz 链路测试
    python tools/swd_test.py --clock 4000000
    python tools/swd_test.py --bench         # 自动找最高可用档，50 轮块读写平均速度

--bench 通过 AHB-AP 块传输读写目标 RAM（默认 1 KiB / 轮，地址 0x20001000），
会覆盖该段内容；目标固件若在用这段内存请换 --addr。
"""

import argparse
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import dap_usb

ACK = {0x01: "OK", 0x02: "WAIT", 0x04: "FAULT", 0x07: "NO ACK"}

KNOWN_IDCODE = {
    0x2BA01477: "ARM Cortex-M SW-DP (r0p0)",
    0x6BA02477: "ARM SW-DP v2 (STM32H7 等)",
    0x0BB11477: "ARM Cortex-M0 SW-DP",
    0x4BA00477: "ARM JTAG-DP",
    0x6BA00477: "ARM JTAG-DP (v2)",
}

# 固件支持的 SWCLK 请求档位（请求向下取档）
TIERS = [96000000, 48000000, 24000000, 12000000, 6000000, 3000000, 1500000, 750000]

REQ_DP_READ_IDCODE = 0x02
REQ_AP_WRITE = 0x0D                    # APnDP=1, RnW=0, A[3:2]=3 (DRW)
REQ_AP_READ = 0x0F                     # APnDP=1, RnW=1, A[3:2]=3 (DRW)
REQ_AP_CSW = 0x01                      # APnDP=1, A[3:2]=0
REQ_AP_TAR = 0x05                      # APnDP=1, A[3:2]=1
CSW_32BIT_INC = 0x23000052


def dp_write(d, addr, value):
    return d.cmd([0x05, 0x00, 0x01, addr] + list(value.to_bytes(4, "little")))


def ap_write(d, req, value):
    return d.cmd([0x05, 0x00, 0x01, req] + list(value.to_bytes(4, "little")))


def block_write(d, words):
    payload = [0x06, 0x00, len(words) & 0xFF, len(words) >> 8, REQ_AP_WRITE]
    for w in words:
        payload += w.to_bytes(4, "little")
    return d.cmd(payload, min_len=4, timeout=5000)


def block_read(d, nwords):
    return d.cmd([0x06, 0x00, nwords & 0xFF, nwords >> 8, REQ_AP_READ],
                 min_len=4 + 4 * nwords, timeout=5000)


def dp_ready(d):
    """返回 IDCODE；清粘滞并上电。"""
    r = d.cmd([0x05, 0x00, 0x01, REQ_DP_READ_IDCODE])
    if r[1] != 1 or r[2] != 0x01:
        return None
    idcode = int.from_bytes(r[3:7], "little")
    dp_write(d, 0x04, 0x500000B2)      # 上电 + 清四类粘滞位
    return idcode


def packet_size(d):
    r = d.info(0x08)
    return int.from_bytes(r, "little") if r else 512


def ap_probe(d, addr, chunk):
    """配置 AHB-AP，写 16 个字再读回，确认数据通路可用。"""
    ap_write(d, REQ_AP_CSW, CSW_32BIT_INC)
    pattern = [0x5A5A0000 | i for i in range(16)]
    for off in range(0, 16, chunk):
        ap_write(d, REQ_AP_TAR, addr + 4 * off)
        r = block_write(d, pattern[off:off + chunk])
        if r[3] != 0x01:
            return False
    for off in range(0, 16, chunk):
        n = min(chunk, 16 - off)
        ap_write(d, REQ_AP_TAR, addr + 4 * off)
        r = block_read(d, n)
        count = r[1] | (r[2] << 8)
        if count != n or r[3] != 0x01:
            return False
        if struct.unpack_from("<%dI" % n, r, 4) != tuple(pattern[off:off + n]):
            return False
    return True


def find_max_clock(d, addr, max_hz, chunk):
    for hz in [t for t in TIERS if t <= max_hz] or [TIERS[-1]]:
        d.cmd([0x11] + list(hz.to_bytes(4, "little")))
        if dp_ready(d) is not None and ap_probe(d, addr, chunk):
            return hz
    return None


def run_bench(d, addr, rounds, block_bytes, chunk):
    nwords = block_bytes // 4
    wr_t, rd_t = [], []
    mismatch = 0
    for rnd in range(rounds):
        pattern = [((rnd << 16) | i) & 0xFFFFFFFF for i in range(nwords)]

        t0 = time.perf_counter()
        for off in range(0, nwords, chunk):
            ap_write(d, REQ_AP_TAR, addr + 4 * off)
            r = block_write(d, pattern[off:off + chunk])
            if r[3] != 0x01:
                return None, None, "第 %d 轮写失败（ack=0x%02X）" % (rnd, r[3])
        wr_t.append(time.perf_counter() - t0)

        got = []
        t0 = time.perf_counter()
        for off in range(0, nwords, chunk):
            n = min(chunk, nwords - off)
            ap_write(d, REQ_AP_TAR, addr + 4 * off)
            r = block_read(d, n)
            if r[3] != 0x01 or (r[1] | (r[2] << 8)) != n:
                return None, None, "第 %d 轮读失败（ack=0x%02X）" % (
                    rnd, r[3] if len(r) > 3 else 0xFF)
            got.extend(struct.unpack_from("<%dI" % n, r, 4))
        rd_t.append(time.perf_counter() - t0)

        mismatch += sum(1 for a, b in zip(pattern, got) if a != b)

    return wr_t, rd_t, 0 if mismatch == 0 else "数据比对错 %d 字" % mismatch


def bench(d, args):
    pkt = packet_size(d)
    chunk = max(1, (pkt - 5) // 4)
    if chunk * 4 + 5 > pkt:
        chunk -= 1
    max_hz = find_max_clock(d, args.addr, args.max_clock, chunk)
    if max_hz is None:
        print("bench  : 找不到可用的 SWCLK 档位（目标无响应）")
        return 1

    flags = None
    try:
        flags = d.cmd([0x85])[1]
    except Exception:
        pass
    read_hz = max_hz // 2 if (flags is not None and flags & 0x01) else max_hz
    print("bench  : 请求档 %.2f MHz，读档 %.2f MHz（PER_DIR_CLK=%s）"
          % (max_hz / 1e6, read_hz / 1e6,
             "on" if flags is not None and flags & 0x01 else "off"))

    wr_t, rd_t, err = run_bench(d, args.addr, args.rounds, args.block, chunk)
    if wr_t is None:
        print("bench  : %s" % err)
        return 1

    n = args.rounds * args.block
    avg_w = n / sum(wr_t) / 1024
    avg_r = n / sum(rd_t) / 1024
    print("rounds : %d × %d B，地址 0x%08X，块命令 %d 字（包 %d B）"
          % (args.rounds, args.block, args.addr, chunk, pkt))
    b = args.block
    print("write  : 平均 %.1f KiB/s（最快 %.1f / 最慢 %.1f）"
          % (avg_w, b / min(wr_t) / 1024, b / max(wr_t) / 1024))
    print("read   : 平均 %.1f KiB/s（最快 %.1f / 最慢 %.1f）"
          % (avg_r, b / min(rd_t) / 1024, b / max(rd_t) / 1024))
    if isinstance(err, str):
        print("数据   : %s" % err)
        return 1
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description="SWD 链路测试")
    ap.add_argument("--clock", type=int, default=1000000, help="SWCLK 请求频率（Hz）")
    ap.add_argument("--bench", action="store_true",
                    help="扫描最高可用档位，跑 N 轮 AHB-AP 块读写并报平均值")
    ap.add_argument("--rounds", type=int, default=50)
    ap.add_argument("--block", type=int, default=1024, help="每轮字节数（4 的倍数，≤4000）")
    ap.add_argument("--addr", type=lambda s: int(s, 0), default=0x20001000,
                    help="目标 RAM 地址（默认 0x20001000，会被覆盖）")
    ap.add_argument("--max-clock", type=lambda s: int(s, 0), default=96000000,
                    help="档位扫描上限（Hz）")
    ap.add_argument("--diag", action="store_true",
                    help="只读 SWD 引擎诊断串（vendor 0x88），不连目标")
    args = ap.parse_args(argv)
    if args.block % 4 or not 4 <= args.block <= 4000:
        print("--block 需为 4 的倍数且 ≤ 4000")
        return 2

    try:
        d = dap_usb.open_dap()
    except IOError as e:
        print("USB: %s" % e)
        return 2

    try:
        print("vendor : %s" % d.info(0x01).decode(errors="replace"))
        print("firmware: %s" % d.info(0x09).decode(errors="replace"))
        if args.diag:
            print("diag   : %r" % dap_usb.swd_diag(d))
            return 0
        print("clock  : %d Hz" % args.clock)

        port = d.cmd([0x02, 0x01])[1]
        print("connect: 0x%02X %s" % (port, "SWD" if port == 0x01 else "失败"))
        if port != 0x01:
            return 1

        d.cmd([0x11] + list(args.clock.to_bytes(4, "little")))
        d.cmd([0x04, 0x00, 0x64, 0x00, 0x00, 0x00])     # idle=0, wait=100, match=0
        d.cmd([0x13, 0x00])                              # data_phase 不重试

        d.cmd([0x12, 56] + [0xFF] * 7)                   # 56 个高电平
        d.cmd([0x12, 16, 0x9E, 0xE7])                    # JTAG-to-SWD
        d.cmd([0x12, 56] + [0xFF] * 7)
        d.cmd([0x12, 32, 0x00, 0x00, 0x00, 0x00])        # 线复位

        r = d.cmd([0x05, 0x00, 0x01, 0x02])              # DP 读 IDCODE
        ack = r[2] if len(r) > 2 else 0
        if r[1] != 1 or ack != 0x01:
            print("IDCODE : 读取失败（count=%d, ack=0x%02X %s）"
                  % (r[1], ack, ACK.get(ack, "?")))
            print("结果   : FAIL（检查目标供电/SWDIO/SWCLK/GND）")
            return 1

        idcode = int.from_bytes(r[3:7], "little")
        print("IDCODE : 0x%08X %s"
              % (idcode, KNOWN_IDCODE.get(idcode, "(未知器件)")))

        # 清 STICKYORUN/STICKYCMP/STICKYERR/WDATAERR，同时保持 CDBGPWRUPREQ|CSYSPWRUPREQ
        d.cmd([0x05, 0x00, 0x01, 0x04, 0xB2, 0x00, 0x00, 0x50])
        r = d.cmd([0x05, 0x00, 0x01, 0x06])              # DP 读 CTRL/STAT
        ctrl = int.from_bytes(r[3:7], "little") if r[1] == 1 and r[2] == 0x01 else None
        if ctrl is None:
            print("CTRL   : 读取失败（ack=0x%02X）" % (r[2] if len(r) > 2 else 0))
        else:
            print("CTRL   : 0x%08X（CDBGPWRUPACK=%d, CSYSPWRUPACK=%d, READOK=%d）"
                  % (ctrl, (ctrl >> 29) & 1, (ctrl >> 31) & 1, (ctrl >> 6) & 1))
            if ctrl & 0xB2:
                print("         注意：STICKYERR/STICKYORUN 未清干净（0x%02X）" % (ctrl & 0xB2))

        if args.bench:
            return bench(d, args)
        print("结果   : PASS")
        return 0
    except Exception as e:
        print("测试异常：%s" % e)
        return 1
    finally:
        d.close()


if __name__ == "__main__":
    sys.exit(main())