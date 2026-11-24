/*
 * Copyright (c) 2013-2017 ARM Limited. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the License); you may
 * not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an AS IS BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 * ----------------------------------------------------------------------
 *
 * $Date:        1. December 2017
 * $Revision:    V2.0.0
 *
 * Project:      CMSIS-DAP Source
 * Title:        DAP_vendor.c CMSIS-DAP Vendor Commands
 *
 *---------------------------------------------------------------------------*/

#include "DAP_config.h"
#include "DAP.h"
#include "usb2uart.h"           /* CDC 串口桥的运行统计（vendor 命令要读它） */
#include "ch32v30x_bkp.h"
#include "ch32v30x_pwr.h"
#include "ch32v30x_rcc.h"

/* 0x82 ENTER_DFU：置位后由 App/dap_main.c 的 chry_dap_handle() 延迟复位，
 * 这样 [0x82][1] 的响应能先发出去。BKP_DR1 的魔术字与 Bootloader/bl.h 一致。 */
volatile uint8_t g_dap_enter_dfu = 0u;

/* App/SW_DP_GPIO.c：0x84/0x85 兼容接口（GPIO 引擎无 SPI 调优项） */
extern void    swd_tune_set(uint8_t flags);
extern uint8_t swd_tune_get(void);

/* App/SW_DP_GPIO.c：0x88 SWD_DIAG 的诊断文本（正常返回 NULL） */
extern const char *swd_diag_string(void);


//**************************************************************************************************
/**
\defgroup DAP_Vendor_Adapt_gr Adapt Vendor Commands
\ingroup DAP_Vendor_gr
@{

The file DAP_vendor.c provides template source code for extension of a Debug Unit with
Vendor Commands. Copy this file to the project folder of the Debug Unit and add the
file to the MDK-ARM project under the file group Configuration.
*/

/** Process DAP Vendor Command and prepare Response Data
\param request   pointer to request data
\param response  pointer to response data
\return          number of bytes in response (lower 16 bits)
                 number of bytes in request (upper 16 bits)

[HS-DAPLink] 这是**实际生效的那一份**。

为什么是它生效：DAP/Source/DAP.c:1667 有一个 `__WEAK` 的同名默认实现，
被本文件的强定义在链接期覆盖。所以：

  * 要新增 vendor 命令 -> **改这里**，不要改 DAP.c 的那份（改了不生效，
    而且不报错、bin 也不变）
  * 下面 `#if 0` 里是 ARM 上游自带的示例（"收到数据字节 1 就回 'X'"），
    保留原样、**没有编译进去**，不是本项目遗留的垃圾

本项目实现的 vendor 命令（2026-10 起）：

  | 命令 | ID | 请求 | 响应 |
  | --- | --- | --- | --- |
  | `CDC_STATS`   | `ID_DAP_Vendor0` (0x80) | 1 字节 | 见下 |
  | `CDC_STATS_RST` | `ID_DAP_Vendor1` (0x81) | 1 字节 | 1 字节（仅 ID） |
  | `ENTER_DFU`  | `ID_DAP_Vendor2` (0x82) | 1 字节（0xA5） | 2 字节（ID + 1），随后设备复位进 U 盘模式 |
  | `SWD_DIAG`   | `ID_DAP_Vendor8` (0x88) | 1 字节 | 2 + N 字节：ID、长度 N、N 字节文本；正常 N = 0 |

  `CDC_STATS` 的响应（46 字节，小端）：

      偏移  0  命令 ID (0x80)
            1  版本 = 1
            2  rx_total    u32   目标 -> 主机 累计搬运字节
            6  tx_total    u32   主机 -> 目标 累计搬运字节
           10  rx_drop     u32   上行环满丢掉的字节
           14  rx_lap      u32   上行 DMA"整圈覆盖"次数（每次至少丢一整圈）
           18  tx_drop     u32   下行环满丢掉的字节（加背压后应恒 0）
           22  tx_blocked  u32   背压生效次数（暂缓重挂 CDC OUT）
           26  tx_isr      u32   TX 完成中断次数
           30  rearm       u32   成功重挂 CDC OUT 的次数
           34  bad_nbytes  u32   OUT 回调字节数超过一个 MPS 的次数
           38  rx_noise    u32   因 FE/NE（非法帧）被丢弃的噪声字节
           42  rx_ring     u16
           44  tx_ring     u16

      共 46 字节。rx_noise 是 2026-11 追加的字段，加在尾部：
      旧的 42 字节解析仍然成立，只是读不到这一项。

  为什么要暴露它：CDC 桥以前溢出是**静默的**（环形缓冲满就截断、返回值被丢），
  主机无法判断"发出去 1 MB 到底收全了没有"。有了这组计数，
  测试脚本可以直接问探针，而不是靠"数据比对了才发现少了一段"。
  主机侧工具见 `tools/cdc_stats.py`。
*/
uint32_t DAP_ProcessVendorCommand(const uint8_t *request, uint8_t *response) {
  uint32_t num = (1U << 16) | 1U;

  *response++ = *request;        // copy Command ID

  switch (*request++) {          // first byte in request is Command ID
    case ID_DAP_Vendor0: {       // CDC_STATS
      struct usb2uart_stats st;
      uint32_t i;

      usb2uart_get_stats(&st);

      *response++ = 1U;          // 版本
      num++;

#define PUT_U32(v)                                        \
      do {                                                \
        uint32_t _v = (uint32_t)(v);                      \
        for (i = 0U; i < 4U; i++) {                       \
          *response++ = (uint8_t)(_v >> (8U * i));        \
          num++;                                          \
        }                                                 \
      } while (0)

      PUT_U32(st.rx_total);
      PUT_U32(st.tx_total);
      PUT_U32(st.rx_drop);
      PUT_U32(st.rx_lap);
      PUT_U32(st.tx_drop);
      PUT_U32(st.tx_blocked);
      PUT_U32(st.tx_isr);
      PUT_U32(st.rearm);
      PUT_U32(st.bad_nbytes);
      PUT_U32(st.rx_noise);     /* 2026-11 追加：被 FE/NE 闸门丢掉的噪声字节 */

#undef PUT_U32

      *response++ = (uint8_t)(st.rx_ring_size & 0xFFu);
      *response++ = (uint8_t)(st.rx_ring_size >> 8);
      *response++ = (uint8_t)(st.tx_ring_size & 0xFFu);
      *response++ = (uint8_t)(st.tx_ring_size >> 8);
      num += 4U;
      break;
    }

    case ID_DAP_Vendor1:         // CDC_STATS_RST（见文件头命令表）
      usb2uart_reset_stats();
      break;

    default:
#if 0                            // example user command
      num += 1U << 16;           // increment request count
      if (*request == 1U) {      // when first command data byte is 1
        *response++ = 'X';       // send 'X' as response
        num++;                   // increment response count
      }
#endif
      break;

    case ID_DAP_Vendor2:         // ENTER_DFU（0x82）：[0x82][0xA5] -> [0x82][1]
      if (*request == 0xA5u) {
        g_dap_enter_dfu = 1u;
        *response++ = 1u;
        num++;
      }
      break;
    case ID_DAP_Vendor3:  break;
    case ID_DAP_Vendor4: {       // SWD_TUNE_SET（0x84）：[0x84][flags] -> [0x84][flags]
      swd_tune_set(*request);
      *response++ = swd_tune_get();
      num++;
      break;
    }

    case ID_DAP_Vendor6: {       // CMD_HIST（0x86）：[0x86][index] -> 8 个 u32 计数
      extern uint32_t dap_hist[32];
      uint32_t base = (uint32_t)(*request) * 8u;
      uint32_t i, k;

      for (i = 0u; i < 8u; i++) {
        uint32_t v = (base + i < 32u) ? dap_hist[base + i] : 0u;
        for (k = 0u; k < 4u; k++) {
          *response++ = (uint8_t)(v >> (8u * k));
          num++;
        }
      }
      break;
    }

    case ID_DAP_Vendor7: {       // LAST_CONF（0x87）：[swd_conf, idle, wr_lo, wr_hi, mr_lo, mr_hi, 0, 0]
      extern uint8_t dap_last_conf[8];
      uint32_t i;

      for (i = 0u; i < 8u; i++) {
        *response++ = dap_last_conf[i];
        num++;
      }
      break;
    }

    case ID_DAP_Vendor5: {       // SWD_TUNE_GET（0x85）：[0x85] -> [0x85][flags]
      *response++ = swd_tune_get();
      num++;
      break;
    }

    case ID_DAP_Vendor8: {       // SWD_DIAG（0x88）：[0x88] -> [0x88][len][文本]
      const char *s = swd_diag_string();
      uint8_t n = 0u, i;

      if (s != 0) {
        while (s[n] != '\0' && n < 120u) {
          n++;
        }
      }
      *response++ = n;
      num++;
      for (i = 0u; i < n; i++) {
        *response++ = (uint8_t)s[i];
        num++;
      }
      break;
    }
    case ID_DAP_Vendor9:  break;
    case ID_DAP_Vendor10: break;
    case ID_DAP_Vendor11: break;
    case ID_DAP_Vendor12: break;
    case ID_DAP_Vendor13: break;
    case ID_DAP_Vendor14: break;
    case ID_DAP_Vendor15: break;
    case ID_DAP_Vendor16: break;
    case ID_DAP_Vendor17: break;
    case ID_DAP_Vendor18: break;
    case ID_DAP_Vendor19: break;
    case ID_DAP_Vendor20: break;
    case ID_DAP_Vendor21: break;
    case ID_DAP_Vendor22: break;
    case ID_DAP_Vendor23: break;
    case ID_DAP_Vendor24: break;
    case ID_DAP_Vendor25: break;
    case ID_DAP_Vendor26: break;
    case ID_DAP_Vendor27: break;
    case ID_DAP_Vendor28: break;
    case ID_DAP_Vendor29: break;
    case ID_DAP_Vendor30: break;
    case ID_DAP_Vendor31: break;
  }

  return (num);
}

///@}
