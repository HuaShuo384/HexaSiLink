# HexaSiLink — CH32V305 CMSIS-DAP v2 调试器

简体中文 | [English](README_EN.md)

基于 **CH32V305GBU6**（RISC-V RV32IMAC，**超频至 216 MHz**（12 MHz HSE × 18），USBHS 480 Mbps）的 DAPLink 调试工具，软件核心采用 **CherryDAP框架**（DAP+CherryUSB+CherryRB）高速协议栈：**SWD 默认帧由 GPIO 汇编引擎产生**（数据相零延时循环，低速档走带延时的 C 路径），同时支持 JTAG 调试与一路 CDC 虚拟串口，WinUSB 免驱，Keil / pyOCD / OpenOCD 直接识别。

当前版本 **v1.3.12**（`DAP_Info` 上报 `1.3.12`），VID:PID = `0x0D28:0x0204`。固件分区：`0x0000-0x3FFF` Bootloader（U 盘升级），`0x4000` 镜像头，`0x4100` 应用。

## 实测性能

| 项目 | OpenOCD 0.12.0-7 | pyOCD 0.44.1 |
| --- | --- | --- |
| SWD 写，24 MHz 请求，16 KiB 块 | **1230 KiB/s** | **1260 KiB/s** |
| SWD 读，24 MHz 请求，16 KiB 块 | **1156 KiB/s** | **976 KiB/s** |
| SWD 写 / 读，12 MHz 请求 | 968 / 803 KiB/s | 959 / 698 KiB/s |
| SWD 写 / 读，4 MHz 请求 | 331 / 306 KiB/s | 316 / 280 KiB/s |
| SWD 写 / 读，48 / 96 MHz 请求＊ | 1230 / 1156 KiB/s | 1260 / 976 KiB/s |
| SWD 块读 / 块写（DAP_Transfer 口径，24 MHz，1 KiB） | — | 734 / 729 KB/s |
| CDC 串口，13.5 Mbps（USART1 上限） | — | **1.28 MiB/s = 线速 99.5%，1 MiB ×3 回环零丢字节** |
| JTAG，请求时钟最高 11 MHz | 实测 TCK ≈ 4.2 MHz（随接线变化），F103 上 AP 读 460 / 写 435 KB/s | — |

同一目标、同一工具下对比旧固件（v1.1.0，192 MHz，SPI 引擎；pyOCD，16 KiB）：24 MHz 读 722 → **976**、写 892 → **1260** KiB/s；12 MHz 读 550 → **698**、写 648 → **959**；4 MHz 读 214 → **280**、写 227 → **316**。

＊ 24 MHz 及以上请求共用同一个“零延时”数据循环；48 / 96 MHz 请求不会再连接失败，但实际吞吐与 24 MHz 档相同。引擎当前最高有效速率约 15~16 MHz（由 GPIO 循环与 SWDIO 的 1T45 决定，未用示波器标定 SWCLK）。参考工程 akaLinkCompact 在 216 MHz 下的 2 MB/s 写 / 1.6 MB/s 读来自其 **SPI2 + DMA** 路径（54 MHz 数据相）和双 1T45 前端；本板全 GPIO 路径目前是 1.23 MiB/s 写 / 0.95 MiB/s 读。

注：v1.3.11 用 `START_DRIVE` 的 DIR 建立周期预计算写首 bit，省掉写帧里 4 条独立指令；v1.3.10 把顶速 `DAP_TransferBlock` 的读/写循环整体放进汇编，每块只初始化一次 GPIO 常量、header、CFGLR 和线状态，数据直接在 DAP 缓冲区内打包；WAIT/FAULT 仍回退到逐字循环重试。v1.3.9 在零延时档使用无 `DLY` 的快速 header；v1.3.8 把读循环改成软件流水，低/高各 5 周期。v1.3.7 起删除了数据采样窗口并把写 parity 折进 ACK 等待；ACK 始终 6 NOP，降到 5 NOP 会在 96M 建连阶段出现 `ACK=3`/无 ACK。ACK 高电平采样尝试后持续块读出错，已回退。表中 GD32 的 24/48/96M 数据为 v1.3.0 实测，尚未在 GD32 上复测。v1.3.12 只动了 CDC 接收侧（帧错误闸门 + `rx_noise` 统计，见「特性」），SWD / JTAG 路径未改，上表数据仍为 v1.3.11 实测。

**STM32F103C6T6（4 KiB RAM 块）**：12 MHz 请求下 pyOCD 写 930 / 读 699 KiB/s，OpenOCD 写 952 / 读 805 KiB/s，图案校验通过。v1.3.0 上 24 MHz 请求会在 ACK 阶段返回 `ACK=3`；v1.3.1 起 ACK 保留 6 NOP 采样裕量，v1.3.4 数据窗口默认关闭，24 MHz 仍需重新上板验证，未验证前建议 12 MHz。

**STM32H743（64 KiB AXI SRAM 块，0x24000000）**：v1.3.11 下 24 / 48 / 96 MHz 请求均可从复位直接 `reset halt`，各连续 10/10 通过。96 MHz 请求（64 KiB）：OpenOCD 0.12 写 1795 / 读 1348 KiB/s，4 KiB ×100 轮读 1356 / 写 1761 KiB/s，8 轮 64 KiB 图案校验通过；512B 与 4/8/16 B 小块校验也通过。24 MHz 请求：pyOCD 写 1.54 MiB/s / 读 876 KiB/s（best）。12 MHz 请求：pyOCD 写 945 / 读 605 KiB/s；4 MHz 请求：OpenOCD 写 320 / 读 303 KiB/s。Keil 的 Max Clock 在连接前固定，24 MHz 可直接烧录。

## 特性

- **SWD**：标准 CMSIS-DAP v2 传输、块传输、SWJ 序列，GPIO 汇编引擎，24 MHz 及以上请求稳定
- **JTAG**：扫描链、DP 上电、AP 读写、软件复位；请求时钟最高 11 MHz
- **CDC 串口桥**：USART + DMA 搬运，最高 13.5 Mbps（PCLK2/16，1 MiB 回环 1.27 MiB/s、零错字节），4 KB 环形缓冲队列 + 背压，连续大包无损；接收侧带帧错误闸门，FE/NE 判定为线路噪声的字节整批丢弃（断开目标时手指碰 RXD 不再误点 ACT），丢弃量可由 `vendor 0x80` 的 `rx_noise` 读出
- **软硬件复位**：nRESET 引脚 / 主机写 `AIRCR` / `DAP_ResetTarget` 0x0A
- **指示灯**：STA 就绪（蓝色 LED ，当 USB 正常枚举完成时亮起）、ACT 活动（绿色 LED ，有数据交互时闪烁）
- **U 盘升级**：应用通过 USB vendor 0x82 主动进入 Bootloader（`tools/dfu_enter.py` 或 `build/bl_enter.exe`），拖入镜像即可升级；日常升级不需要 WCH-LinkE，救砖才需要

## 快速开始

### 1. 编译
双击根目录 `build.cmd`（包装 `build.ps1`；命令行等价 `mingw32-make merged`），产出：

| 文件 | 用途 |
| --- | --- |
| `build/merged.hex` | 一次烧录：MRS / WCH-LinkUtility，基址 **0x08000000**、**开 Erase All** |
| `build/merged.bin` | 一次烧录：`python tools/probe_flash.py --merged`（WCH-LinkE，0x0） |
| `build/app.bin` | 日常升级：拖进 U 盘；或单独烧应用（基址 **0x08004000**、Erase-All 关） |
| `build/bl.bin` | Bootloader（0x0） |

只需 **MounRiver Studio**（自带 RISC-V GCC 与 make）+ **Python 3**。MRS 工程入口为 `Application/Application.wvproj` 与 `Bootloader/Bootloader.wvproj`；应用工程 post-build 会自动回填 0x4000 镜像头。

### 2. 首次烧写 / 救砖
探针 DEBUG 口接 **WCH-LinkE**：

```
python tools/probe_flash.py --merged
```

### 3. 日常升级（U 盘，不需要 WCH-LinkE）
运行 `python tools/dfu_enter.py`（或双击 `build/bl_enter.exe`），等 **HexaSiLink** 盘出现，把 `build/app.bin` 拖进去，约 1 s 后自动跳回 DAP。详见"固件升级"。

### 4. 上板自检（可选）
```
python tools/swd_test.py --bench                      # SWD：最高档 + 50 轮平均读写
python tools/jtag_test.py --ir 4,5 --index 0 --bench  # JTAG：IDCODE + 读吞吐
python tools/cdc_test.py --echo --baud 13500000      # CDC：13.5 Mbps 1 MiB 回环
```


## 固件升级（U 盘）

Bootloader 挂在下面三种情况：应用 CRC 校验失败、看门狗复位、应用通过 vendor 命令
`0x82` 主动请求。**没有硬件短接入口**，只能由运行中的应用通过 USB 下发指令。

1. 确认应用正在运行且 USB 已枚举（蓝色 STA 灯亮）
2. 运行 `python tools/dfu_enter.py`，或双击 `build/bl_enter.exe`；等卷标为 **HexaSiLink** 的 U 盘出现（ACT 慢闪）
3. 把 `build/app.bin`（就是 `Application/build/CH32V305HSDAP.bin`，自带头部）拖进盘里；校验通过后自动跳回 DAP
4. 盘中 `INFO.TXT` 显示序列号、Bootloader/固件版本和 CRC 校验结果

如果应用已停止运行且看门狗/CRC 都没触发，USB 指令发不进去，只能用 WCH-LinkE + `probe_flash.py --merged` 救砖。

> **注意**：Bootloader 不能用 U 盘自更新。从旧版（带 TDI 短接入口）升级到本版本，需要一次 WCH-LinkE 烧录合并镜像（见下）。

首次迁移或救砖（合并镜像，含 Bootloader，一次烧录）：

```
make merged
python tools/probe_flash.py --merged     # 0x0 起，WCH-LinkE
# 或用 build/merged.hex 在 MRS / WCH-LinkUtility 里下载
```

日常只刷应用：

```
make app
python tools/probe_flash.py              # build/app.bin 写到 0x4000
```

## 硬件开源

原理图 / PCB 工程：[立创开源硬件平台](https://oshwhub.com/huashuo0804/project_xwfgmjhk)

## 参考工程

同领域的其他 CMSIS-DAP 实现，对本项目的思路与性能对标有参考价值：

| 工程 | 平台与做法 | 参考点 |
| --- | --- | --- |
| [akaLinkCompact](https://github.com/akkako/akaLinkCompact) | CH32V30x @216 MHz，CMSIS-DAP v2.1（SWD / JTAG / VCOM / HID 配置）；`main` 分支的 SWD 数据相走 SPI2 + DMA（54 MHz），`gpio_asm_opt` 分支改用 GPIO 汇编引擎 | ① 复位后经软件中断在 M 模式跳应用（Bootloader 用同一做法，见 `Bootloader/User/main.c`）；② 本项目的全 GPIO 汇编 SWD 引擎参考了其 `gpio_asm_opt` 分支：`SW_DP/SW_DP_GPIO_Fast_Opt.s` 汇编快路径 + `SW_DP_GPIO.c` C 慢路径的双路径结构，对应本工程的 `App/SWD_GPIO_Fast.S` 与 `App/SW_DP_GPIO.c` |

> akaLinkCompact 仓库**未声明许可证**（GitHub 上没有 LICENSE 文件）。这里只记录参考关系；
> 若后续要在代码层面直接复用其源码，需先向作者取得授权。

## 目录

```
CH32V305GBU6/
├── Application/      应用工程（MRS 工程名 Application，链接 0x4100）
│   └── App/ DAP/ CherryUSB/ CherryRB/ User/ Ld/   固件代码 + DAP 核心 + USB 栈 + 链接脚本
├── Bootloader/       BL 工程（链接 0x0000）：FAT12 卷、镜像校验/跳转、USB 服务模式
├── Library/          共享库（MRS 链接文件夹引用）
│   ├── CH32V30x 外设库：Core/ Debug/ Peripheral/ Startup/ System/
│   └── CherryUSB：common/ core/ port/ class/{cdc,msc}
├── build/            顶层构建产物：bl.bin / app.bin / merged.bin(.hex)
├── Makefile          顶层：make app / bl / merged
├── build.cmd / build.ps1      一键构建合并固件（双击即可）
├── tools/            fw.py / probe_flash.py / dfu_enter.py / bl_enter + swd_test / jtag_test / cdc_test
└── README.md / README_EN.md / LICENSE
```

## 许可证

本项目自有代码以 **Apache-2.0** 发布，Copyright 2026 HexaSilicon，全文见 [LICENSE](LICENSE)。

> v1.3.12 之前为 LGPL-3.0。改为 Apache-2.0 是因为下表所有第三方组件本身就是
> Apache-2.0（WCH 外设库为 WCH 自有许可），统一到宽松许可后整体分发与商用集成
> 都不再受 LGPL 对组合作品/重链接的约束；各组件的原始版权与许可声明保留不动。

引用的开源框架保留各自原始许可证：

| 组件 | 位置 | 许可证 | 修改说明 |
| --- | --- | --- | --- |
| CherryDAP / DAPLink 核心 | `DAP/` | Apache-2.0 | `DAP.c` 的 `DAP_JTAG_Configure` 增加 TAP 数上界钳位与 IR 长度保护（改动处带 `[HS-DAPLink]` 注释） |
| JTAG 引擎参考实现 | `App/JTAG_DP.c` | Apache-2.0（ARM CMSIS-DAP） | 相对上游仅 `JTAG_DevEnsure()` 与复位扩展段两处改动 |
| CherryUSB | `CherryUSB/` | Apache-2.0 | 原样引入 |
| CherryRB | `CherryRB/` | Apache-2.0 | 原样引入 |
| WCH 外设库 | `Core/` `Peripheral/` `Startup/` `Debug/` | WCH 版权（见各文件头部） | 原样引入 |
