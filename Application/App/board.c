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

/* 探针串号：固定 8 字符 = "0000" + UID 的 20 位 Base32。
 * 前 4 个 0 是 pyOCD 的 Mbed board ID 保留位（0000 = 通用固件，见
 * dap_main.c 的串号说明）；后 4 位由 96 位 UID 的 FNV-1a 低 20 位编码，
 * 字符表去掉 I/L/O/U，打印和口读时不易混淆。 */
static char s_serial[9];

static void board_serial_init(void)
{
    static const char b32[] = "0123456789ABCDEFGHJKMNPQRSTVWXYZ";
    const uint8_t *uid = (const uint8_t *)0x1FFFF7E8u;
    uint32_t h = 2166136261u;
    uint32_t v;
    int i;

    for (i = 0; i < 12; i++) {
        h ^= uid[i];
        h *= 16777619u;
    }
    v = h & 0xFFFFFu;                   /* 20 bit -> 4 x 5 bit */
    s_serial[0] = '0';
    s_serial[1] = '0';
    s_serial[2] = '0';
    s_serial[3] = '0';
    s_serial[4] = b32[(v >> 15) & 0x1Fu];
    s_serial[5] = b32[(v >> 10) & 0x1Fu];
    s_serial[6] = b32[(v >> 5) & 0x1Fu];
    s_serial[7] = b32[v & 0x1Fu];
    s_serial[8] = '\0';
}

const char *board_serial(void)
{
    return s_serial;
}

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
    board_serial_init();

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
