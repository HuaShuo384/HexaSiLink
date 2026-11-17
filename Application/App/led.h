/**
 * @file    led.h
 * @brief   DAPLink 风格的状态指示灯（STA / ACT），均为低电平点亮。
 *
 *  STA (PC12)  探针是否就绪
 *              主机配置完 USB 设备即点亮（枚举成功、COM 口出现）。不亮 =
 *              没上电、固件损坏、或主机没识别。与目标的调试链路建立后保持点亮。
 *
 *  ACT (PC11)  是否有数据在动
 *              可重触发单稳态：每次 SWD 传输 / SWJ 序列 / CDC 字节都重置一个
 *              短计时器，超时熄灭。有数据在动就亮，链路空闲就灭。
 */

#ifndef __LED_H
#define __LED_H

#include <stdint.h>

/**
 * @brief  配置 LED 引脚与 ACT 的活动计时基准。
 * @note   调用一次即可；GPIO 时钟必须已经打开（board_init() 负责）。
 */
void led_init(void);

/**
 * @brief  USB 已配置：点亮 STA。
 */
void led_usb_configured(void);

/**
 * @brief  USB 复位或断开：熄灭 STA，并强制 ACT 熄灭。
 */
void led_usb_down(void);

/**
 * @brief  上报一次"有数据在动"，重置 ACT 的点亮计时。
 * @note   极轻量，可在中断里调用。
 */
void led_activity(void);

/**
 * @brief  推进 ACT 的计时，超时后熄灭。
 * @note   必须在主循环里被定期调用。
 */
void led_poll(void);

#endif /* __LED_H */
