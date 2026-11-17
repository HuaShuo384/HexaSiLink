/**
 * @file    led.c
 * @brief   DAPLink 风格状态灯：STA（就绪）与 ACT（有数据在动），均为低电平点亮。
 *          各灯含义见 App/led.h。
 *
 * Why this does NOT use the CMSIS-DAP LED scheme
 * ----------------------------------------------
 * CMSIS-DAP defines LED_CONNECTED / LED_RUNNING, driven exclusively by the
 * DAP_HostStatus command, so the host tool decides what the LEDs do:
 *
 *     DAP_HostStatus(0, v) -> LED_CONNECTED_OUT(v)   "a debugger is attached"
 *     DAP_HostStatus(1, v) -> LED_RUNNING_OUT(v)     "the target is running"
 *
 * That is a fine scheme, but it gives quite different behaviour from the usual
 * DAPLink pair on a board wired like this one: ACT would mean "a debug session
 * is open" (lit solidly, never blinking, and off again the moment the tool
 * disconnects), and both LEDs would stay dark when no tool is running -- so
 * there would be no way to tell "probe is up and enumerated" from "probe is
 * dead".  pyOCD never even sends TARGET_RUNNING=1, so STA would never light.
 *
 * So on this board the two LEDs get the DAPLink meanings instead, and the
 * CMSIS-DAP macros in App/DAP_config.h are compiled to no-ops.  The probe
 * still answers DAP_HostStatus successfully; it just does not let it drive
 * the LEDs.  If strict CMSIS-DAP LED behaviour is ever wanted, delete the
 * no-op macros and this module's calls to led_sta()/led_act().
 */

#include "ch32v30x.h"
#include "system_ch32v30x.h"
#include "DAP_config.h"
#include "led.h"

/* TIM2 free running at 100 kHz: 10 us per tick, wrapping every 655 ms.
 * Timestamps are compared with uint16_t subtraction, which stays correct
 * across the wrap. */
#define LED_TICK_HZ         100000u
#define LED_ACT_HOLD_MS     50u
#define LED_ACT_HOLD_TICKS  ((LED_TICK_HZ / 1000u) * LED_ACT_HOLD_MS)

static volatile uint16_t led_act_stamp = 0u;
static volatile uint8_t  led_act_lit   = 0u;

/**
 * @brief  取 APB1 定时器时钟频率（Hz）。
 * @return TIM2 的实际输入时钟。
 * @note   与 STM32F1（WCH 照抄的那套时钟树）一致：只要 APB1 预分频不是 1，
 *         APB1 上定时器的时钟就是 PCLK1 的 **2 倍**。本板 PPRE1=/2、HCLK=216 MHz，
 *         PCLK1 是 108 MHz 而 TIM2 实际拿 216 MHz。这里若按 PCLK1 算，
 *         每个 ACT 保持时间都会变成两倍长。
 */
static uint32_t apb1_timer_hz(void)
{
    uint32_t pre = (RCC->CFGR0 >> 8) & 0x7u;
    uint32_t pclk1;

    if (pre & 0x4u) {
        pclk1 = SystemCoreClock >> ((pre & 0x3u) + 1u);
    } else {
        pclk1 = SystemCoreClock;
    }
    if (pre >= 0x4u) {
        pclk1 *= 2u;
    }
    return pclk1;
}

/**
 * @brief  直接驱动 STA 灯（PC12）。
 * @param  on  非 0 = 点亮（拉低）。
 */
static void led_sta(uint32_t on)
{
    if (on) {
        PIN_LED_STA_PORT->BCR  = (1u << PIN_LED_STA_BIT);   /* active low */
    } else {
        PIN_LED_STA_PORT->BSHR = (1u << PIN_LED_STA_BIT);
    }
}

/**
 * @brief  直接驱动 ACT 灯（PC11）。
 * @param  on  非 0 = 点亮（拉低）。
 */
static void led_act(uint32_t on)
{
    if (on) {
        PIN_LED_ACT_PORT->BCR  = (1u << PIN_LED_ACT_BIT);
    } else {
        PIN_LED_ACT_PORT->BSHR = (1u << PIN_LED_ACT_BIT);
    }
}

/**
 * @brief  配置 LED 引脚与 ACT 的活动计时基准（TIM2 @100 kHz 自由运行）。
 * @note   引脚方向由 board_init() 一并配好；本函数只把两灯置灭并启动 TIM2。
 */
void led_init(void)
{
    uint32_t timclk = apb1_timer_hz();
    uint32_t psc    = timclk / LED_TICK_HZ;

    if (psc == 0u) {
        psc = 1u;
    }

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    TIM2->PSC    = (uint16_t)(psc - 1u);
    TIM2->ATRLR  = 0xFFFFu;
    TIM2->SWEVGR = 0x0001u;             /* UG: reload PSC immediately */
    TIM2->CNT    = 0u;
    TIM2->CTLR1 |= 0x0001u;             /* CEN: start counting */

    /* Both LEDs off until the host configures us.  The pin direction is set up
     * in board_init() together with the other board GPIOs. */
    led_act_lit = 0u;
    led_act(0);
    led_sta(0);
}

/**
 * @brief  USB 已配置：点亮 STA。
 */
void led_usb_configured(void)
{
    led_sta(1);
}

/**
 * @brief  USB 复位/断开：熄灭 STA，并强制 ACT 熄灭。
 */
void led_usb_down(void)
{
    led_sta(0);
    led_act_lit = 0u;
    led_act(0);
}

/**
 * @brief  上报一次『有数据在动』，重置 ACT 的点亮计时。
 * @note   只读一次 TIM2 加一个标志，可在中断里调用。
 */
void led_activity(void)
{
    led_act_stamp = (uint16_t)TIM2->CNT;
    if (!led_act_lit) {
        led_act_lit = 1u;
        led_act(1);
    }
}

/**
 * @brief  推进 ACT 计时；超过 LED_ACT_HOLD_MS 就把灯熄灭。
 * @note   必须在主循环里定期调用。
 */
void led_poll(void)
{
    /* 主机是否还在 —— 外供电时拔掉 USB 线，STA 灯要能熄灭
     * ------------------------------------------------------------
     * 症状：STA 灯是纯事件驱动的（USBD_EVENT_CONFIGURED 点亮，RESET /
     * DISCONNECTED 熄灭）。但外供电时拔掉 USB 线，VBUS 检测脚没有变化，
     * 协议栈收不到 DISCONNECTED，灯就一直亮着。
     *
     * 修法：用硬件给的"主机走了"信号 —— 主机每 1 ms 发一个 SOF，拔线后
     * 总线上没有 SOF，USBHS 约 3 ms 后进挂起。
     *
     * 分层：端口层负责**报告状态**，这里只**消费**它，端口层不直接点灯。
     *   `usb_dc_usbhs.c`  USBD_IRQHandler() 在 USBHS_SUSPEND 中断里
     *                      置 g_usb_bus_suspended = 1
     *   `led.c`（这里）     消费后清 0，调用 led_usb_down()
     *
     * 注意：SUSPEND 中断必须使能（`usb_dc_init` 的 `USBHS_SUSPEND_EN`）。
     * 只读 INT_FG 而不使能 INT_EN 是不可靠的 —— 实测"有概率"才置位。
     *
     * 开销：读一个 volatile 字节，发生在主循环，对时序与吞吐无影响。
     */
    {
        extern volatile uint8_t g_usb_bus_suspended;

        if (g_usb_bus_suspended) {
            g_usb_bus_suspended = 0u;
            led_usb_down();
        }
    }

    if (led_act_lit &&
        ((uint16_t)((uint16_t)TIM2->CNT - led_act_stamp) >= LED_ACT_HOLD_TICKS)) {
        led_act_lit = 0u;
        led_act(0);
    }
}
