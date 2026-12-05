# HexaSiLink — CH32V305 CMSIS-DAP v2 调试器

简体中文 | [English](README_EN.md)

基于 **CH32V305GBU6**（RISC-V RV32IMAC，**超频至 216 MHz**（12 MHz HSE × 18），USBHS 480 Mbps）的 DAPLink 调试工具，软件核心采用 **CherryDAP框架**（DAP+CherryUSB+CherryRB）高速协议栈：**SWD 默认帧由 GPIO 汇编引擎产生**（数据相零延时循环，低速档走带延时的 C 路径），同时支持 JTAG 调试与一路 CDC 虚拟串口，WinUSB 免驱，Keil / pyOCD / OpenOCD 直接识别。

当前版本 **v1.3.12**（`DAP_Info` 上报 `1.3.12`），VID:PID = `0x0D28:0x0204`。固件分区：`0x0000-0x3FFF` Bootloader（U 盘升级），`0x4000` 镜像头，`0x4100` 应用。

## 实测性能

### SWD（20 MHz 请求）

单目标、单方向 400 KiB、4 KiB 块（1024 × 32-bit）、100 轮平均；主机 xPack OpenOCD 0.12.0+dev-02228。

| 目标 | RAM 读 | RAM 写 | 全片擦除 | 全片编程 | 全片校验 | 全片擦编验 |
| --- | --- | --- | --- | --- | --- | --- |
| STM32F407VET6<br>512 KB / 192 KB | 1.499 MB/s | **1.963 MB/s** | 113.6 KB/s<br>4.616 s | **140.0 KB/s**<br>3.745 s | 909.6 KB/s<br>0.576 s | 58.7 KB/s<br>8.937 s |
| STM32F103C6T6<br>32 KB / 10 KB | **1.506 MB/s** | **1.969 MB/s** | 1390.2 KB/s<br>0.024 s | 30.6 KB/s<br>1.072 s | 929.1 KB/s<br>0.035 s | 29.0 KB/s<br>1.131 s |
| GD32F303CCT6A<br>256 KB / 48 KB | 1.101 MB/s | 1.427 MB/s | 297.4 KB/s<br>0.881 s | 43.0 KB/s<br>6.091 s | 919.0 KB/s<br>0.285 s | 36.1 KB/s<br>7.257 s |
| STM32H743ZIT6<br>2 MB / 1 MB | 1.365 MB/s | 1.812 MB/s | 484.9 KB/s<br>4.325 s | 139.6 KB/s<br>15.023 s | 741.8 KB/s<br>2.827 s | 94.6 KB/s<br>22.175 s |

（目标名下方为 Flash / RAM 容量；每个耗能指标下一行为该项耗时。）

- **最佳请求频率**：16 MHz 请求时已进入零延时运行，RAM 读写速度达到最高；此时数据相频率 24 MHz，有效数据时钟 22.2 MHz，请求更高的频率收益基本为 0。
- **超高速体现在链路效率**：SWD 请求时钟高不等于速度快。市面便宜的下载器多工作在 USB 全速而非高速，RAM 写多在 0.1–0.5 MB/s、全片编程 20–50 KB/s；HexaSiLink 为 1.963 MB/s 写、140.0 KB/s 编程，叠加制作成本即超高性价比。

### CDC 虚拟串口（13.5 Mbaud 8N1）

| 测试项 | 结果 | 说明 |
| --- | --- | --- |
| 单向发送 TX | **1.348 MB/s** | 99.9% 线速，连续写 8 MiB |
| 回环吞吐 | **1.177 MB/s** | 87.2% 线速，4 KiB 块写后读回，半双工往返 |
| 延迟 p50 / p95 / p99 | 0.050 / 0.070 / 0.088 ms | 1 字节 ping-pong，5000 次，零超时 |
| 完整性 | **0 错误** | 32 MiB / 8192 块逐块比对 |
| 理论线速 | 1.350 MB/s | 13.5 Mbaud 8N1，由 UART 侧决定，非 USB 上限 |

双 DMA + 双 4 KB 环形缓冲（USART1 收发全 DMA 搬运，CPU 只做批量拷贝）、下行零拷贝（TX DMA 直接指向环形缓冲线性区）、USB 背压（环不足一个 MPS 时暂不重挂 OUT，主机被 NAK 而非静默丢数据）、上行一次最多 2048 B 提交 CDC IN。

### JTAG（STM32F103C6T6）

JTAG 未作特殊优化，速度较慢，可用但不是卖点。

| 最高请求时钟 | 实测 TCK | AP 吞吐 |
| --- | --- | --- |
| 11 MHz | ≈ 4.2 MHz | 读 460 · 写 435 KB/s |

表中的 MB/s、KB/s 沿用开源页原始单位。

## 特性

- **SWD**：标准 CMSIS-DAP v2 传输、块传输、SWJ 序列，GPIO 汇编引擎，16 MHz 请求即进零延时，20 MHz 请求实测 RAM 写 1.963 MB/s / 读 1.499 MB/s
- **JTAG**：扫描链、DP 上电、AP 读写、软件复位；请求时钟最高 11 MHz
- **CDC 串口桥**：USART + DMA 搬运，最高 13.5 Mbps（PCLK2/16，单向 1.348 MB/s = 99.9% 线速、回环 1.177 MB/s、32 MiB 零错字节），双 4 KB 环形缓冲 + 背压，连续大包无损；接收侧带帧错误闸门，FE/NE 判定为线路噪声的字节整批丢弃（断开目标时手指碰 RXD 不再误点 ACT），丢弃量可由 `vendor 0x80` 的 `rx_noise` 读出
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

引用的开源框架保留各自原始许可证：

| 组件 | 位置 | 许可证 | 修改说明 |
| --- | --- | --- | --- |
| CherryDAP / DAPLink 核心 | `DAP/` | Apache-2.0 | `DAP.c` 的 `DAP_JTAG_Configure` 增加 TAP 数上界钳位与 IR 长度保护（改动处带 `[HS-DAPLink]` 注释） |
| JTAG 引擎参考实现 | `App/JTAG_DP.c` | Apache-2.0（ARM CMSIS-DAP） | 相对上游仅 `JTAG_DevEnsure()` 与复位扩展段两处改动 |
| CherryUSB | `CherryUSB/` | Apache-2.0 | 原样引入 |
| CherryRB | `CherryRB/` | Apache-2.0 | 原样引入 |
| WCH 外设库 | `Core/` `Peripheral/` `Startup/` `Debug/` | WCH 版权（见各文件头部） | 原样引入 |
