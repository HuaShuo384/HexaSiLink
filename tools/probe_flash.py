#!/usr/bin/env python3
"""用 WCH-LinkE 把固件刷进**我们这块探针**（CH32V305），然后等它重新枚举。

    python tools/probe_flash.py                       # 刷 build/app.bin 到 0x4000（应用）
    python tools/probe_flash.py --merged              # 刷 build/merged.bin 整片镜像到 0x0
    python tools/probe_flash.py --bin build/xxx.bin   # 指定镜像
    python tools/probe_flash.py --unprotect           # 先解除读保护（会整片擦除）

固件分区：0x0000-0x3FFF = Bootloader，0x4000 = 镜像头，0x4100 = 应用。
--merged 用于把老固件（无 Bootloader）迁移过来，或 Bootloader 本身损坏时救砖；
之后日常升级直接拖 build/app.bin 进 U 盘（或 `python tools/dfu_enter.py` 进盘）。

## 它是怎么工作的

MounRiver 自带的 WCH OpenOCD 支持 `adapter driver wlinke`（WCH-LinkE 的
"RV" 模式，USB 上表现为 `1A86:8010`），配置在
`components/WCH/OpenOCD/OpenOCD/bin/wch-riscv.cfg`：

    adapter driver wlinke / transport select sdi / flash bank wch_riscv @0x00000000

它走的是 WCH 自己的 SDI（不是 CMSIS-DAP），所以**必须用 WCH 的 OpenOCD**，
普通 OpenOCD / pyOCD 认不出这颗 LinkE。

## 两个坑（都踩过）

1. **读保护**：芯片如果开着 RDP，`program` 会报
   `Error: Read-Protect Status Currently Enabled` 并拒绝写入。
   `--unprotect` 走 `flash erase_address unlock`，WCH 的动作是"解除保护 + 整片擦除"。
2. **刷完要等枚举**：`reset exit` 之后探针会重新枚举（约 1~2 s），
   这期间打开 USB 会失败，所以脚本会轮询到 `DAP_Info(0x09)` 能读出版本为止。
"""

import argparse
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

VID, PID = 0x0D28, 0x0204
OUT_EP, IN_EP = 0x02, 0x81

MRS_OCD = Path(r"C:\MounRiver\MounRiver_Studio3\resources\app\resources\win32"
               r"\components\WCH\OpenOCD\OpenOCD\bin\openocd.exe")
OCD_CFG = MRS_OCD.parent / "wch-riscv.cfg"


def run_openocd(commands):
    cmd = [str(MRS_OCD), "-f", str(OCD_CFG)] + [c for c in commands]
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=180)
    out = (p.stdout or "") + (p.stderr or "")
    return out


def wait_probe(timeout=15.0):
    """等探针重新枚举，返回 (version, tune_flags) 或 (None, None)。"""
    import usb.core
    import usb.util

    try:
        from libusb_package import get_libusb1_backend
        backend = get_libusb1_backend()
    except Exception:
        backend = None

    t0 = time.time()
    while time.time() - t0 < timeout:
        dev = usb.core.find(idVendor=VID, idProduct=PID, backend=backend)
        if dev is not None:
            try:
                dev.set_configuration()
            except usb.core.USBError:
                pass
            try:
                usb.util.claim_interface(dev, 0)
                dev.write(OUT_EP, bytes([0x00, 0x09]), timeout=500)
                r = bytes(dev.read(IN_EP, 512, timeout=500))
                ver = "".join(chr(c) for c in r[2:2 + r[1]] if 32 <= c < 127)
                flags = None
                try:
                    dev.write(OUT_EP, bytes([0x85]), timeout=500)
                    flags = bytes(dev.read(IN_EP, 512, timeout=500))[1]
                except usb.core.USBError:
                    pass
                usb.util.release_interface(dev, 0)
                usb.util.dispose_resources(dev)
                return ver, flags
            except Exception:
                pass
        time.sleep(0.5)
    return None, None


def main(argv=None):
    ap = argparse.ArgumentParser(description="用 WCH-LinkE 刷我们的探针")
    ap.add_argument("--bin", default=None,
                    help="默认 build/app.bin（--merged 时为 build/merged.bin）")
    ap.add_argument("--merged", action="store_true",
                    help="刷 Bootloader + 应用（0x0 起，首次迁移/救砖）")
    ap.add_argument("--unprotect", action="store_true", help="先解除读保护（整片擦除）")
    ap.add_argument("--no-flash", action="store_true", help="只连一下，不刷")
    args = ap.parse_args(argv)

    if args.bin is None:
        args.bin = str(ROOT / "build" /
                       ("merged.bin" if args.merged else "app.bin"))
    flash_addr = 0x00000000 if args.merged else 0x00004000

    if not MRS_OCD.exists() or not OCD_CFG.exists():
        print("找不到 WCH OpenOCD 或 wch-riscv.cfg：%s" % MRS_OCD)
        return 2

    if args.unprotect:
        out = run_openocd(["-c", "init", "-c", "halt",
                           "-c", "flash erase_address unlock 0x00000000 0x20000",
                           "-c", "shutdown"])
        ok = "Success to Disable Read-Protect" in out
        print("解除读保护：%s" % ("成功（已整片擦除）" if ok else "未报告成功，继续尝试"))
        if not ok:
            for line in out.splitlines():
                if "Error" in line or "protect" in line.lower():
                    print("   ", line.strip())

    if not args.no_flash:
        binp = Path(args.bin)
        if not binp.exists():
            print("固件不存在：%s" % binp)
            return 2
        data = binp.read_bytes()
        if args.merged:
            if len(data) < 0x4004 or data[0x4000:0x4004] != b"HSDF":
                print("这不是合并镜像：0x4000 处没有 HSDF 头。")
                print("请用 `make merged` 生成 build/merged.bin。")
                return 2
        else:
            if data[:4] != b"HSDF":
                print("app.bin 缺少 256 B 镜像头，不能直接刷。")
                print("请用 `make app` 生成 build/app.bin，或改用 --merged。")
                return 2

        size = binp.stat().st_size
        print("刷写 %s（%d B）到 0x%08X..." % (binp.name, size, flash_addr))
        out = run_openocd(["-c", "init", "-c", "halt",
                           "-c", "program {%s} 0x%08X verify reset exit"
                                 % (str(binp).replace("\\", "/"), flash_addr)])
        ok = ("** Verified OK **" in out) or ("Verified OK" in out)
        if not ok:
            print("刷写失败：")
            for line in out.splitlines():
                if "Error" in line or "Failed" in line or "Protect" in line:
                    print("   ", line.strip())
            if "Read-Protect" in out:
                print("提示：这是读保护，加 --unprotect 重跑")
            return 1

    ver, flags = wait_probe()
    if ver is None:
        print("刷完但探针没有重新枚举（等 15 s 超时）")
        return 1
    extra = "" if flags is None else "，调优位 = 0x%02X" % flags
    print("探针回来了：固件 %s%s" % (ver, extra))
    return 0


if __name__ == "__main__":
    sys.exit(main())
