#!/usr/bin/env python3
"""让探针从应用复位进 Bootloader（U 盘模式），不用跳线。

    python tools/dfu_enter.py

发 CMSIS-DAP vendor 命令 0x82（第 2 字节 0xA5），固件回 [0x82][1] 后置
BKP_DR1 魔术字并复位；Bootloader 随即以 0x0D28:0x0205 枚举并挂 U 盘。

需要 pyusb。Windows 下若默认后端打不开设备，可 pip install libusb-package。
"""

import sys
import time

import usb.core
import usb.util

VID, PID = 0x0D28, 0x0204          # 应用
DFU_PID = 0x0205                   # Bootloader
OUT_EP, IN_EP = 0x02, 0x81


def open_dap():
    try:
        from libusb_package import get_libusb1_backend
        backend = get_libusb1_backend()
    except Exception:
        backend = None
    dev = usb.core.find(idVendor=VID, idProduct=PID, backend=backend)
    if dev is None:
        return None
    try:
        dev.set_configuration()
    except usb.core.USBError:
        pass
    usb.util.claim_interface(dev, 0)
    return dev


def close(dev):
    try:
        usb.util.release_interface(dev, 0)
        usb.util.dispose_resources(dev)
    except Exception:
        pass


def main():
    dev = open_dap()
    if dev is None:
        print("没找到探针 %04X:%04X" % (VID, PID))
        return 2

    try:                            # 丢掉上一次会话残留的 IN 数据
        for _ in range(12):
            dev.read(IN_EP, 4096, timeout=40)
    except usb.core.USBError:
        pass

    try:
        dev.write(OUT_EP, bytes([0x82, 0xA5]), timeout=800)
        print("响应：%s" % bytes(dev.read(IN_EP, 4096, timeout=800)).hex())
    except usb.core.USBError:
        # 固件发完响应约 50 ms 后复位，主机侧读不到是正常的
        print("未收到响应（设备应已复位），继续等 U 盘")
    close(dev)

    t0 = time.time()
    while time.time() - t0 < 10.0:
        if usb.core.find(idVendor=VID, idProduct=DFU_PID) is not None:
            print("已进入 Bootloader：%04X:%04X，U 盘应在 1-2 s 内出现"
                  % (VID, DFU_PID))
            return 0
        time.sleep(0.25)

    print("10 s 内没等到 %04X:%04X。检查 Bootloader 是否已烧录" % (VID, DFU_PID))
    return 1


if __name__ == "__main__":
    sys.exit(main())