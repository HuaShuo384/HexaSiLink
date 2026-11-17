/**
 * @file    main.c
 * @brief   CH32V305GBU6 高速 DAPLink（CMSIS-DAP v2 / WinUSB）入口。
 *
 * 初始化板级、目标串口桥与 DAP 设备后进入主循环。主循环只做三件事，全是
 * 非阻塞轮询：
 *   - chry_dap_handle()  DAP 命令收发（USB 端点）
 *   - usb2uart_handle()  CDC 串口桥的收发搬运
 *   - led_poll()         推进 ACT 灯的活动计时，超时熄灭
 *
 * @note 本固件没有控制台输出：Debug/debug.c 的 printf 侧已被移除。
 */

#include "ch32v30x.h"
#include "board.h"
#include "led.h"
#include "usb2uart.h"

/** @name 由 App/dap_main.c 提供的 DAP 设备接口
 *  @{ */
void chry_dap_init(void);
void chry_dap_handle(void);
/** @} */

/**
 * @brief  程序入口：初始化后进入主循环。
 * @return 不会返回。
 */
int main(void)
{
    SystemCoreClockUpdate();

    board_init();
    usb2uart_init();            /* USART1 on PB15/PA8 (remapped) for the CDC COM port */

    chry_dap_init();

    while (1) {
        chry_dap_handle();
        usb2uart_handle();
        led_poll();             /* expires the ACT activity hold time */
    }
}
