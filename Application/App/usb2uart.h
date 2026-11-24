/**
 * @file    usb2uart.h
 * @brief   USB CDC-ACM 虚拟串口 <-> 目标板 USART1 桥的对外接口，以及端点 / 波特率配置。
 *
 * USB2UART bridge: CDC-ACM virtual COM port <-> USART1 (remapped pins)
 *
 *  PB15  USART1_TX  -> target RX   (USART1_RM=0 + USART1_RM1=1 的重映射组)
 *  PA8   USART1_RX  <- target TX
 *
 * Direction naming note: the board header silkscreen names the pins by signal
 * direction ("RXD"/"TXD"), while the MCU pin names are the USART alternate
 * functions: PB15 = USART1_TX (drives the target's RX), PA8 = USART1_RX.
 * USART1 sits on APB2 (PCLK2 = 216 MHz), so 16x oversampling allows up to
 * PCLK2/16 = 13.5 Mbps.
 *
 * Buffering uses CherryRB ring buffers (chry_ringbuffer): one per direction,
 * single producer / single consumer, so no locking is needed between the main
 * loop and the USART interrupt.
 */

#ifndef __USB2UART_H__
#define __USB2UART_H__

#include <stdint.h>

/** @name CDC 端点地址（接口 1 = comm，接口 2 = data） @{ */
/* CDC endpoints (interface 1 = comm, interface 2 = data) */
#define USB2UART_CDC_INT_EP   0x83
#define USB2UART_CDC_OUT_EP   0x04
#define USB2UART_CDC_IN_EP    0x85
/** @} */

/** @name 批量端点最大包长 @{ */
#define USB2UART_HS_MPS       512
#define USB2UART_FS_MPS       64
/** @} */

#define USB2UART_STRING_INDEX 4      /* string_descriptors[4] in App/dap_main.c */

/** 主机下发 SET_LINE_CODING 之前使用的默认波特率。 */
#define USB2UART_DEFAULT_BAUD 115200u

/**
 * @brief  初始化 USART1（重映射 PB15/PA8）与两个方向的环形缓冲。
 * @note   Initialise USART1 (remapped to PB15/PA8) and the ring buffers.  Call after board_init().
 */
void usb2uart_init(void);

/**
 * @brief  主循环调用：把上行环里的数据搬成 CDC IN 包发往主机。
 */
void usb2uart_handle(void);

/**
 * @brief  USBD_EVENT_CONFIGURED 时调用，挂上第一个 CDC OUT 读。
 * @note   Called on USBD_EVENT_CONFIGURED so the first OUT transfer gets posted.
 */
void usb2uart_usb_configured(void);

/**
 * @brief  CDC OUT 端点回调（主机 -> 目标），由 App/dap_main.c 注册。
 * @param  busid  未使用。
 * @param  ep     未使用。
 * @param  nbytes 本次收到的字节数。
 */
void usb2uart_cdc_out_cb(uint8_t busid, uint8_t ep, uint32_t nbytes);

/**
 * @brief  CDC IN 端点回调（发送完成），由 App/dap_main.c 注册。
 * @param  busid  未使用。
 * @param  ep     未使用。
 * @param  nbytes 未使用。
 */
void usb2uart_cdc_in_cb(uint8_t busid, uint8_t ep, uint32_t nbytes);

/**
 * @brief  CDC 串口桥的运行统计。
 * @note   为什么要有它：这条链路以前**溢出是静默的** —— 环形缓冲满时
 *         `chry_ringbuffer_write` 直接截断，调用方还把返回值丢掉，
 *         主机完全不知道少收了字节。有了这组计数就能回答
 *         "到底丢没丢、丢了多少、是不是被背压挡过"。
 */
struct usb2uart_stats {
    uint32_t rx_total;      /**< 目标 -> 主机 累计搬运字节 */
    uint32_t tx_total;      /**< 主机 -> 目标 累计搬运字节 */
    uint32_t rx_drop;       /**< 上行环满丢掉的字节（目标发得比主机读得快） */
    uint32_t rx_lap;        /**< 上行 **DMA 缓冲**被"整圈覆盖"的次数（每次约 UART_RX_DMA_SIZE = 4096 B 丢失；与 rx_drop 的"环满"是两种不同的丢法） */
    uint32_t tx_drop;       /**< 下行环满丢掉的字节（有背压后应恒为 0） */
    uint32_t tx_blocked;    /**< 因环满而暂缓重挂 CDC OUT 的次数（背压生效次数） */
    uint32_t tx_isr;        /**< TX 完成中断进入次数（背压恢复链路的"心跳"） */
    uint32_t rearm;         /**< 成功重挂 CDC OUT 的次数 */
    uint32_t bad_nbytes;    /**< OUT 回调里 nbytes > 一个 MPS 的次数（正常恒 0）*/
    uint32_t rx_noise;      /**< 因 FE/NE（非法帧）被丢弃的字节：目标未接时手指碰 RXD、悬空拾噪都记在这里 */
    uint16_t rx_ring_size;  /**< 上行环容量 */
    uint16_t tx_ring_size;  /**< 下行环容量 */
};

/**
 * @brief  读一份运行统计快照。
 * @param  out  输出结构，不可为 NULL。
 */
void usb2uart_get_stats(struct usb2uart_stats *out);

/**
 * @brief  清零运行统计（例如测一轮之前先归零）。
 */
void usb2uart_reset_stats(void);

#endif /* __USB2UART_H__ */
