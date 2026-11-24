#!/usr/bin/env python3
"""定位「ACT 灯为什么闪」：采样一段时间，看是哪条路径在产生活动。

ACT 灯在应用固件里只有三个点亮来源（App/led.c 的 led_activity()）：

  1. App/dap_main.c   收到会搬数据的 DAP 命令（Transfer / SWJ_Sequence /
                      SWJ_Pins / ResetTarget ...）—— 主机工具在轮询或重连
  2. App/usb2uart.c   主机 -> 目标 的 CDC 数据（tx_total）
  3. App/usb2uart.c   目标 -> 主机 的 CDC 数据（rx_total）

所以只要在**什么都不做**的情况下采一段时间的计数器，就能判定：

  rx_total 涨、命令计数不涨  -> PA8 上有假起始位（UART 噪声），一个假字节闪一下
  命令计数涨                 -> 主机侧工具在周期性访问探针（不是固件问题）
  tx_total 涨                -> 主机在往 COM 口写字节
  全都不涨                   -> 闪的不是 led_activity()：去查 Bootloader 慢闪
                                （Bootloader/User/main.c 里 1 Hz 亮灭）

用法：
    python tools/act_diag.py            # 采样 15 s
    python tools/act_diag.py -t 60      # 采样 60 s（闪得很稀时用这个）
    python tools/act_diag.py --reset    # 先把计数清零再采

注意：脚本自己发的 vendor 0x80 / 0x86 不进入命令直方图（DAP.c 只统计
request[0] < 32 的命令），也不会点亮 ACT，所以不会污染观测结果。
"""

import argparse
import struct
import sys
import time

import dap_usb

# DAP.c 的 dap_hist[] 按命令 ID 索引，这里只列会点亮 ACT 的那几个 + 常用管理命令。
CMD_NAMES = {
    0x00: "DAP_Info", 0x01: "DAP_HostStatus", 0x02: "DAP_Connect",
    0x03: "DAP_Disconnect", 0x04: "DAP_TransferConfigure",
    0x05: "DAP_Transfer*", 0x06: "DAP_TransferBlock*", 0x07: "DAP_TransferAbort",
    0x08: "DAP_WriteABORT*", 0x09: "DAP_Delay", 0x0A: "DAP_ResetTarget*",
    0x10: "DAP_SWJ_Pins*", 0x11: "DAP_SWJ_Clock", 0x12: "DAP_SWJ_Sequence*",
    0x13: "DAP_SWD_Configure", 0x14: "DAP_JTAG_Sequence*",
    0x15: "DAP_JTAG_Configure", 0x16: "DAP_JTAG_IDCODE", 0x1D: "DAP_SWD_Sequence*",
}
# 带 * 的命令在 App/dap_main.c 的 dap_cmd_moves_data() 白名单里，会点亮 ACT。


def read_hist(d):
    """vendor 0x86：32 个命令计数器，每次取 8 个。"""
    counters = []
    for index in range(4):
        r = d.cmd([0x86, index], min_len=1 + 32)   # [ID][8 x u32]，ID 之后就是计数
        counters.extend(struct.unpack_from("<8I", r, 1))
    return counters


def snapshot(d):
    return {"stats": dap_usb.read_cdc_stats(d), "hist": read_hist(d)}


def main():
    ap = argparse.ArgumentParser(description="定位 ACT 灯闪烁的来源")
    ap.add_argument("-t", "--seconds", type=float, default=15.0,
                    help="采样时长（秒），默认 15")
    ap.add_argument("--reset", action="store_true", help="采样前先清零 CDC 计数")
    args = ap.parse_args()

    try:
        d = dap_usb.open_dap()
    except Exception as exc:
        print("打不开探针：%s" % exc)
        print("提示：先关掉占用它的调试器（Keil / pyOCD / OpenOCD / VS Code）。")
        return 2

    try:
        if args.reset:
            dap_usb.reset_cdc_stats(d)

        a = snapshot(d)
        print("采样 %.0f s，这期间请保持「什么都不做」……" % args.seconds)
        time.sleep(args.seconds)
        b = snapshot(d)
    finally:
        d.close()

    print()
    print("%-26s %12s %12s %12s" % ("CDC 统计", "开始", "结束", "增量"))
    print("-" * 66)
    for key in ("rx_total", "tx_total", "rx_noise", "rx_drop", "rx_lap",
                "bad_nbytes"):
        print("%-26s %12d %12d %+12d"
              % (key, a["stats"][key], b["stats"][key],
                 b["stats"][key] - a["stats"][key]))

    print()
    print("%-26s %12s %12s %12s" % ("DAP 命令", "开始", "结束", "增量"))
    print("-" * 66)
    hits = []
    for cmd in range(32):
        delta = b["hist"][cmd] - a["hist"][cmd]
        if delta == 0:
            continue
        hits.append((cmd, delta))
        print("%-26s %12d %12d %+12d"
              % (CMD_NAMES.get(cmd, "0x%02X" % cmd),
                 a["hist"][cmd], b["hist"][cmd], delta))
    if not hits:
        print("（这段时间内没有任何 DAP 命令到达）")

    rx = b["stats"]["rx_total"] - a["stats"]["rx_total"]
    tx = b["stats"]["tx_total"] - a["stats"]["tx_total"]
    noise = b["stats"]["rx_noise"] - a["stats"]["rx_noise"]
    moves = sum(delta for cmd, delta in hits
                if cmd in (0x05, 0x06, 0x08, 0x0A, 0x10, 0x12, 0x14, 0x1D))

    print()
    print("判定：")
    if noise:
        print("  * rx_noise 在涨（+%d 字节）：PA8 上确实有非法帧（FE/NE），"
              "已经被噪声闸门整批丢弃。" % noise)
        print("    这些字节不进环、不发 USB，所以不会点亮 ACT —— 行为符合预期。")
    if rx or tx or moves:
        if rx and not moves and not tx:
            print("  * rx_total 在涨（+%d 字节），命令与主机写都没有 -> "
                  "PA8(USART1_RX) 上收到了假字节。" % rx)
            print("    就是这些噪声字节经 CDC IN 路径点亮了 ACT。"
                  "目标没接时该脚只有芯片内部上拉（约 30~50k），")
            print("    接插件/排线当天线拾到毛刺就会伪造一个起始位。")
        if tx:
            print("  * tx_total 在涨（+%d 字节）：主机在往 COM 口写数据。" % tx)
        if moves:
            print("  * 有会搬数据的 DAP 命令到达（%d 条）：主机侧工具在访问探针，"
                  "ACT 是按设计亮的。" % moves)
    elif not noise:
        print("  * 三个来源都没有活动，说明这段 ACT 不是 led_activity() 点亮的。")
        print("    去查 Bootloader：服务模式（U 盘 HexaSiLink）下 ACT 以 1 Hz 慢闪"
              "（亮 500 ms / 灭 500 ms）。")
        print("    Bootloader/User/main.c 第 186-191 行。")

    return 0


if __name__ == "__main__":
    sys.exit(main())
