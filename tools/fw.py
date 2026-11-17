#!/usr/bin/env python3
"""固件镜像工具：post-build 回填镜像头、合并整片镜像。

    python tools/fw.py patch  Application/obj/Application.elf            # 链接后自动调用
    python tools/fw.py merged build/bl.bin build/app.bin build/merged.bin  # 同时输出 .hex

布局：0x0000 Bootloader，0x4000 256 B 镜像头，0x4100 应用。
merged 的 .hex 用 0x08000000 物理地址，供 WCH-LinkUtility / MRS 一次下载。
头字段与 Bootloader/bl.h 的 bl_header_t 一致（小端）：

    0x00 magic 'HSDF' | 0x04 hdr_ver=1 | 0x08 img_len | 0x0C img_crc(zlib)
    0x10 fw_ver[8] | 0x18 build_time[20] | 0x2C desc[24]
    0x44 hw_ver[8] | 0x4C hw_time[20]

patch 只依赖 MounRiver 自带的 riscv-none-embed-objcopy，无第三方包。
"""

import argparse
import binascii
import re
import shutil
import struct
import subprocess
import sys
import tempfile
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

HDR_ADDR = 0x4000
IMG_MAX = 0x20000 - HDR_ADDR          # 0x1C000，含 256 B 头
SECTION = ".image_header"
APP_SECTIONS = (".init", ".vector", ".text", ".data")

OBJCOPY_CANDIDATES = (
    Path("C:/MounRiver/MounRiver_Studio3/resources/app/resources/win32"
         "/components/WCH/Toolchain/RISC-V Embedded GCC/bin/riscv-none-embed-objcopy.exe"),
    Path("C:/MounRiver/MounRiver_Studio2/resources/app/resources/win32"
         "/components/WCH/Toolchain/RISC-V Embedded GCC/bin/riscv-none-embed-objcopy.exe"),
)


def default_version():
    text = (ROOT / "Application" / "App" / "DAP_config.h").read_text(
        encoding="utf-8", errors="ignore")
    found = re.findall(r'#define\s+DAP_FW_VERSION_STR\s+"([^"]+)"', text)
    return found[-1] if found else "0.0.0"


def fixed(text, size):
    data = text.encode("ascii", "replace")[:size]
    return data + b"\x00" * (size - len(data))


def build_header(app_len, app_crc, ver, when=None,
                 desc="CMSIS-DAP v2 HS 216M", hwver="v1.0"):
    if when is None:
        when = datetime.now().strftime("%Y/%m/%d %H:%M:%S")
    hdr = struct.pack(
        "<IHHII8s20s24s8s20s",
        0x46445348, 1, 0, app_len, app_crc,
        fixed(ver, 8), fixed(when, 20), fixed(desc, 24), fixed(hwver, 8), fixed(when, 20),
    )
    return hdr + b"\xFF" * (0x100 - len(hdr))


def find_objcopy():
    for exe in OBJCOPY_CANDIDATES:
        if exe.exists():
            return exe
    exe = shutil.which("riscv-none-embed-objcopy")
    if exe:
        return Path(exe)
    print("找不到 riscv-none-embed-objcopy.exe（检查 MounRiver 安装路径/PATH）")
    return None


def run(cmd):
    p = subprocess.run([str(c) for c in cmd], capture_output=True, text=True)
    if p.returncode != 0:
        print("命令失败：%s\n%s" % (" ".join(str(c) for c in cmd), p.stderr or p.stdout))
        raise SystemExit(1)
    return p


def cmd_patch(elf_arg):
    objcopy = find_objcopy()
    if objcopy is None:
        return 2

    elf = Path(elf_arg)
    if not elf.exists():                       # MRS post-build 的 cwd 是 <project>/obj
        elf = Path("obj") / elf.name
    if not elf.exists():
        print("找不到 ELF：%s" % elf_arg)
        return 2

    tmp = Path(tempfile.mkdtemp())
    app_bin = tmp / "app.bin"
    run([objcopy, "-O", "binary", *sum((("-j", s) for s in APP_SECTIONS), ()),
         elf, app_bin])

    app = app_bin.read_bytes()
    crc = binascii.crc32(app) & 0xFFFFFFFF
    ver = default_version()
    hdr = tmp / "hdr.bin"
    hdr.write_bytes(build_header(len(app), crc, ver))

    patched = tmp / "patched.elf"
    run([objcopy, "--update-section", "%s=%s" % (SECTION, hdr), elf, patched])
    shutil.move(str(patched), str(elf))

    run([objcopy, "-O", "binary", "-j", SECTION,
         *sum((("-j", s) for s in APP_SECTIONS), ()),
         elf, elf.with_suffix(".bin")])
    run([objcopy, "-O", "ihex", elf, elf.with_suffix(".hex")])
    shutil.rmtree(tmp, ignore_errors=True)

    print("image header: app %d B, crc 0x%08X, ver %s" % (len(app), crc, ver))
    return 0


def write_ihex(path, data, base):
    """把从 base 开始的连续数据写成 Intel HEX（32 位扩展地址）。"""
    def extended(upper):
        rec = bytes([2, 0, 0, 4, (upper >> 8) & 0xFF, upper & 0xFF])
        return ":%s%02X" % (rec.hex().upper(), (-sum(rec)) & 0xFF)

    upper = base >> 16
    lines = [extended(upper)]
    for off in range(0, len(data), 16):
        if ((base + off) >> 16) != upper:
            upper = (base + off) >> 16
            lines.append(extended(upper))
        chunk = data[off:off + 16]
        addr = (base + off) & 0xFFFF
        rec = bytes([len(chunk), addr >> 8, addr & 0xFF, 0x00]) + chunk
        lines.append(":%s%02X" % (rec.hex().upper(), (-sum(rec)) & 0xFF))
    lines.append(":00000001FF")
    Path(path).write_text("\n".join(lines) + "\n", encoding="ascii")


def cmd_merged(bl_path, app_path, out_path):
    bl = Path(bl_path).read_bytes()
    app = Path(app_path).read_bytes()
    if len(bl) > HDR_ADDR:
        print("Bootloader %d B 超过 0x%X" % (len(bl), HDR_ADDR))
        return 2
    if app[:4] != b"HSDF":
        print("app.bin 缺少 256 B 镜像头（应由 post-build 的 fw.py patch 回填）")
        return 2
    if len(app) > IMG_MAX:
        print("应用镜像 %d B 超过 0x%X" % (len(app), IMG_MAX))
        return 2

    out = bl + b"\xFF" * (HDR_ADDR - len(bl)) + app
    out_path = Path(out_path)
    out_path.write_bytes(out)
    hex_path = out_path.with_suffix(".hex")
    write_ihex(hex_path, out, 0x08000000)
    print("bl %d B + app %d B -> merged %d B (0x%X)"
          % (len(bl), len(app), len(out), len(out)))
    print("一次烧录：%s（hex，物理地址 0x08000000）或 %s（bin）"
          % (hex_path.name, out_path.name))
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("patch", help="链接后把镜像头写进 ELF 并导出 bin/hex")
    p.add_argument("elf")

    p = sub.add_parser("merged", help="Bootloader + 应用镜像 -> 0x0 起的整片镜像")
    p.add_argument("bl_bin")
    p.add_argument("app_bin")
    p.add_argument("out_bin")

    args = ap.parse_args(argv)
    if args.cmd == "patch":
        return cmd_patch(args.elf)
    return cmd_merged(args.bl_bin, args.app_bin, args.out_bin)


if __name__ == "__main__":
    sys.exit(main())