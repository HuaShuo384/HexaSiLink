#!/usr/bin/env python3
"""最小 CMSIS-DAP v2 USB 封装，供 tools/ 下测试脚本复用。

    import dap_usb
    d = dap_usb.open_dap()
    print(d.info(0x09))          # 固件版本
    d.close()

依赖 pyusb；Windows 下优先用 libusb-package 自带的 libusb 后端。
"""

import struct

import usb.core
import usb.util

VID, PID = 0x0D28, 0x0204
OUT_EP, IN_EP = 0x02, 0x81
DAP_OK = 0x00


def _backend():
    try:
        from libusb_package import get_libusb1_backend
        return get_libusb1_backend()
    except Exception:
        return None


class DAP:
    def __init__(self, read_size=4096):
        self.dev = usb.core.find(idVendor=VID, idProduct=PID, backend=_backend())
        if self.dev is None:
            raise IOError("没找到探针 %04X:%04X" % (VID, PID))
        try:
            self.dev.set_configuration()
        except usb.core.USBError:
            pass
        usb.util.claim_interface(self.dev, 0)
        self.read_size = read_size

    def cmd(self, payload, timeout=2000, min_len=2):
        self.dev.write(OUT_EP, bytes(payload), timeout=timeout)
        r = bytes(self.dev.read(IN_EP, self.read_size, timeout=timeout))
        if len(r) < min_len:
            raise IOError("响应过短（%d 字节）：%s" % (len(r), r.hex()))
        return r

    def drain(self, tries=12):
        for _ in range(tries):
            try:
                self.dev.read(IN_EP, self.read_size, timeout=30)
            except usb.core.USBError:
                break

    def info(self, ident):
        r = self.cmd([0x00, ident])
        return r[2:2 + r[1]]

    def close(self):
        try:
            usb.util.release_interface(self.dev, 0)
            usb.util.dispose_resources(self.dev)
        except Exception:
            pass


def open_dap(read_size=4096):
    d = DAP(read_size)
    d.drain()
    return d


def read_cdc_stats(d):
    """vendor 0x80：CDC 桥累计计数（见 DAP_vendor.c 命令表）。

    响应 46 字节；rx_noise 是 2026-11 追加在尾部的字段（旧的 42 字节
    解析不受影响，只是读不到它）。
    """
    r = d.cmd([0x80], min_len=46)
    u32 = lambda off: struct.unpack_from("<I", r, off)[0]   # noqa: E731
    u16 = lambda off: struct.unpack_from("<H", r, off)[0]   # noqa: E731
    return {
        "rx_total": u32(2), "tx_total": u32(6),
        "rx_drop": u32(10), "rx_lap": u32(14),
        "tx_drop": u32(18), "tx_blocked": u32(22),
        "tx_isr": u32(26), "rearm": u32(30), "bad_nbytes": u32(34),
        "rx_noise": u32(38),
        "rx_ring": u16(42), "tx_ring": u16(44),
    }


def reset_cdc_stats(d):
    d.cmd([0x81], min_len=1)          # 固件只回命令 ID，1 字节


def swd_diag(d):
    """vendor 0x88：SWD 引擎诊断串；正常为空串。"""
    r = d.cmd([0x88], min_len=2)
    return r[2:2 + r[1]].decode(errors="replace")