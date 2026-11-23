/**
 * @file    board.h
 * @brief   板级支持：时钟/GPIO 初始化、目标复位线、USBHS 底层初始化。
 *
 * 引脚分配（CH32V305GBU6 高速 DAPLink）：
 *  PA5  SWCLK / TCK
 *  PA7  SWDO / TMS   -> 1T45 A side
 *  PA6  SWDI         <- 1T45 B side (always input)
 *  PB10 SWDIO_DIR    -> 1T45 DIR, 1 = probe drives
 *  PA4  GPIO in    <- TDO
 *  PC3  GPIO out   -> TDI
 *  PC2  GPIO out   -> NMOS gate (high = target NRST low)
 *  PC11 LED ACT (active low)
 *  PC12 LED STA (active low)
 *  PB6  USBHS UD-
 *  PB7  USBHS UD+
 *  PB15 USART1_TX / PA8 USART1_RX -> target UART (USB2UART bridge; USART1 重映射)
 */

#ifndef __BOARD_H__
#define __BOARD_H__

#include <stdint.h>

/**
 * @brief  初始化系统时钟与全部板级 GPIO。
 * @note   必须最先调用；LED 与各引擎的端口配置都依赖它先把时钟打开。
 */
void board_init(void);

/**
 * @brief  探针串号（固定 8 字符："0000" + UID 的 20 位 Base32）。
 * @return 指向静态字符串的指针，生命周期为整个程序。
 */
const char *board_serial(void);

/**
 * @brief  驱动目标复位线（PC2 -> NMOS 栅极，高电平拉低目标 NRST）。
 * @param  assert  非 0 = 按住复位；0 = 释放。
 */
void board_target_reset(int assert);

/**
 * @brief  USBHS PHY/PLL 与中断使能（CherryUSB 的 usb_dc_low_level_init 钩子）。
 */
void usb_dc_low_level_init(void);

#endif /* __BOARD_H__ */
