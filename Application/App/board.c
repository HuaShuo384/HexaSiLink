/**
 * @file    board.c
 * @brief   板级初始化：中断分组、延时、GPIO 端口、目标复位线与 USBHS PHY。
 *
 * 只管"把板子点亮"：各调试引擎（SWD/JTAG/UART）的引脚方向由它们自己在
 * PORT_*_SETUP() 里配，本文件不越界。
 */

#include "ch32v30x.h"
#include "board.h"
#include "debug.h"
#include "led.h"

#include "DAP_config.h"

/** @name GPIO 半字节（4 位）配置字
 *  CH32V30x 的 CFGLR 管 PA0..PA7、CFGHR 管 PA8..PA15，每位脚占 4 bit。
 *  @{ */
#define NIB_OUT_PP   0x3u   /* CNF=00 MODE=11 : output push-pull 50 MHz  */
#define NIB_OUT_OD   0x7u   /* CNF=01 MODE=11 : output open-drain 50 MHz */
#define NIB_IN_FLOAT 0x4u   /* CNF=01 MODE=00 : input floating           */
#define NIB_IN_PU    0x8u   /* CNF=10 MODE=00 : input pull-up/down       */
#define NIB_AF_PP    0xBu   /* CNF=10 MODE=11 : alternate function PP    */
/** @} */

/**
 * @brief  板级初始化：中断优先级分组、SysTick 延时、GPIO 端口与复位线。
 * @note   PA4/PA5/PA6/PA7 不在这里配 —— 它们由 PORT_SWD_SETUP() 负责。
 */
void board_init(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    Delay_Init();

    /* Clear the reset cause so the next reset is unambiguous.  The flags used
     * to be captured at boot and published through DAP_Info(9) while the SWD
     * engine was being brought up; that channel is gone (it is the firmware
     * version now), so there is nothing left to publish. */
    RCC->RSTSCKR |= RCC_RMVF;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA |
                           RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_GPIOC |
                           RCC_APB2Periph_AFIO, ENABLE);

    /* PC11 (ACT) and PC12 (STA) are configured here as plain outputs and left
     * dark; App/led.c owns their meaning from then on.  See App/led.h. */
    GPIOC->CFGHR = (GPIOC->CFGHR & ~(0xFu << 12) & ~(0xFu << 16))
                 | ((uint32_t)NIB_OUT_PP << 12)
                 | ((uint32_t)NIB_OUT_PP << 16);
    GPIOC->BSHR = (1u << 11) | (1u << 12);
    led_init();


    /* ---- PC2 = NMOS gate (low = released), PC3 = TDI (low) ---- */
    GPIOC->CFGLR = (GPIOC->CFGLR & ~(0xFu << 8) & ~(0xFu << 12))
                 | ((uint32_t)NIB_OUT_PP << 8)
                 | ((uint32_t)NIB_OUT_PP << 12);
    GPIOC->BCR  = (1u << 2);        /* gate low -> target out of reset */
    GPIOC->BCR  = (1u << 3);        /* TDI low while idle               */

    /* PA4 (TDO) / PA5 / PA6 / PA7 are configured by PORT_SWD_SETUP(). */
}

/**
 * @brief  驱动目标复位线（PC2 推挽 -> NMOS 栅极）。
 * @param  assert  非 0 = 拉低目标 NRST；0 = 释放。
 */
void board_target_reset(int assert)
{
    if (assert) {
        GPIOC->BSHR = (1u << 2);    /* gate high -> NMOS pulls NRST low */
    } else {
        GPIOC->BCR  = (1u << 2);    /* gate low  -> released            */
    }
}

/* ------------------------------------------------------------------ */
/* CherryUSB device controller low level hook                          */
/* ------------------------------------------------------------------ */

/**
 * @brief  CherryUSB 的设备控制器底层钩子：配 USBHS PLL 并使能 USBHS 中断。
 */
void usb_dc_low_level_init(void)
{
    /* USBHS PLL: HSE 12 MHz -> 4 MHz reference -> 480 MHz PHY clock,
     * core clock divided by 3 (the sequence used by akaLinkCompact on 12 MHz).
     * 换晶振时这一行必须跟着改：RCC_USBHSPLLCKREFCLK_* 只接受 3/4/5/8 MHz。 */
    RCC_USBCLK48MConfig(RCC_USBCLK48MCLKSource_USBPHY);
    RCC_USBHSPLLCLKConfig(RCC_HSBHSPLLCLKSource_HSE);
    RCC_USBHSConfig(RCC_USBPLL_Div3);
    RCC_USBHSPLLCKREFCLKConfig(RCC_USBHSPLLCKREFCLK_4M);
    RCC_USBHSPHYPLLALIVEcmd(ENABLE);

    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_USBHS, ENABLE);

    NVIC_EnableIRQ(USBHS_IRQn);
}
