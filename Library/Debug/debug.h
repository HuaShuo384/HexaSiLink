/**
 * @file    debug.h
 * @brief   延时函数（Delay_Init / Delay_Us / Delay_Ms）。
 *
 * NOTE: this started as WCH's "UART Printf, Delay functions" header.  The
 * printf side (USART_Printf_Init / SDI_Printf_Enable / _write and the DEBUG_*
 * and SDI_PR* macros that selected its backend) has been removed: a debug probe
 * has no console to print to, and leaving it in meant main() opened USART1 on
 * PA9 -- a pin this board does not use -- just to print a banner nobody reads.
 *
 * 原始文件信息（WCH）：
 *   File Name          : debug.h
 *   Author             : WCH
 *   Version            : V1.0.0
 *   Date               : 2021/06/06
 *
 * Copyright (c) 2021 Nanjing Qinheng Microelectronics Co., Ltd.
 * Attention: This software (modified or not) and binary are used for
 * microcontroller manufactured by Nanjing Qinheng Microelectronics.
 */
#ifndef __DEBUG_H
#define __DEBUG_H

#ifdef __cplusplus
 extern "C" {
#endif

#include "ch32v30x.h"

/**
 * @brief  初始化延时基准（SysTick，1 us 一跳）。
 * @note   必须在任何 Delay_Us/Delay_Ms 之前调用；board_init() 里已调用。
 */
void Delay_Init(void);

/**
 * @brief  忙等延时，微秒级。
 * @param  n  延时长度（微秒）。
 */
void Delay_Us (uint32_t n);

/**
 * @brief  忙等延时，毫秒级。
 * @param  n  延时长度（毫秒）。
 */
void Delay_Ms (uint32_t n);

#ifdef __cplusplus
}
#endif

#endif 



