/**
 * @file    debug.c
 * @brief   基于 SysTick 的忙等延时（Delay_Us / Delay_Ms）与 _sbrk。
 *
 * NOTE: this started as WCH's "UART Printf, Delay functions" file.  The printf
 * side (USART_Printf_Init / SDI_Printf_Enable / _write and the SDI debug mailbox
 * at 0xE0000380) has been removed -- a debug probe has no console, and keeping
 * it made main() open USART1 on PA9 purely to print a banner.  Delay_* and
 * _sbrk stay: board_init() needs Delay_Init().
 *
 * 原始文件信息（WCH）：
 *   File Name          : debug.c
 *   Author             : WCH
 *   Version            : V1.0.0
 *   Date               : 2021/06/06
 *
 * Copyright (c) 2021 Nanjing Qinheng Microelectronics Co., Ltd.
 * Attention: This software (modified or not) and binary are used for
 * microcontroller manufactured by Nanjing Qinheng Microelectronics.
 */
#include "debug.h"

/* ptrdiff_t: used by _sbrk below.  It used to arrive transitively through the
 * <stdio.h> that the printf side of this file pulled in. */
#include <stddef.h>

static uint8_t  p_us = 0;
static uint16_t p_ms = 0;

/**
 * @brief  初始化延时基准：按 SystemCoreClock 算出每微秒/每毫秒的 SysTick 计数。
 * @note   Delay_Us/Delay_Ms 之前必须先调用；board_init() 里已调用。
 */
void Delay_Init(void)
{
    p_us = SystemCoreClock / 8000000;
    p_ms = (uint16_t)p_us * 1000;
}

/**
 * @brief  微秒级忙等延时。
 * @param  n  延时长度（微秒）。
 * @note   走 SysTick 的单次比较模式，等 SR 的 COUNTFLAG 置位后关掉计数器；
 *         全程忙等，不做调度。
 */
void Delay_Us(uint32_t n)
{
    uint32_t i;

    SysTick->SR &= ~(1 << 0);
    i = (uint32_t)n * p_us;

    SysTick->CMP = i;
    SysTick->CTLR |= (1 << 4);
    SysTick->CTLR |= (1 << 5) | (1 << 0);

    while((SysTick->SR & (1 << 0)) != (1 << 0))
        ;
    SysTick->CTLR &= ~(1 << 0);
}

/**
 * @brief  毫秒级忙等延时。
 * @param  n  延时长度（毫秒）。
 */
void Delay_Ms(uint32_t n)
{
    uint32_t i;

    SysTick->SR &= ~(1 << 0);
    i = (uint32_t)n * p_ms;

    SysTick->CMP = i;
    SysTick->CTLR |= (1 << 4);
    SysTick->CTLR |= (1 << 5) | (1 << 0);

    while((SysTick->SR & (1 << 0)) != (1 << 0))
        ;
    SysTick->CTLR &= ~(1 << 0);
}

/**
 * @brief  newlib 的堆增长钩子：在 _end 与 _heap_end 之间划堆。
 * @param  incr  请求增加的字节数。
 * @return 成功返回本次分配的起始地址；越界返回 (void *)-1。
 * @note   链接脚本给出 _end / _heap_end，超出即失败，不会踩到栈。
 */
__attribute__((used)) void *_sbrk(ptrdiff_t incr)
{
    extern char _end[];
    extern char _heap_end[];
    static char *curbrk = _end;

    if ((curbrk + incr < _end) || (curbrk + incr > _heap_end))
    return NULL - 1;

    curbrk += incr;
    return curbrk - incr;
}



