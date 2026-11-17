/**
 * @file    DAP_config.h
 * @brief   CMSIS-DAP 硬件抽象层：CH32V305GBU6 高速 DAPLink 的引脚映射、时钟延时与 LED 配置。
 * @note    本文件只有宏和 __STATIC_INLINE 小函数，不含状态。真正的时序逻辑在
 *          App/SW_DP_GPIO.c（SWD，GPIO/汇编引擎）和 App/JTAG_DP.c（JTAG，纯位拆）里。
 *
 * CMSIS-DAP Configuration for CH32V305GBU6 High-Speed DAPLink
 *
 * Target : WCH CH32V305GBU6 (RV32IMAC, **192 MHz 超频**（16 MHz HSE × 12）, USBHS 480 Mbps)
 * Stack  : CherryUSB (port/ch32/legacy/ch32hs) + CherryDAP (DAPLink core)
 *
 * Pin map (2026-11 1T45 revision, see 新版硬件信息.txt)
 * -----------------------------------------------------------------
 *   PA5  SWCLK       output, plain push-pull
 *   PA7  SWDO        1T45 A side, output while the probe drives
 *   PA6  SWDI        1T45 B side, always an input
 *   PB10 SWDIO_DIR   1T45 direction (1 = probe -> target)
 *   PA4  TDO         input
 *   PC3  TDI         output
 *   PC2  nRESET      push-pull -> NMOS gate (high = target NRST low)
 *   PC11 LED ACT     (active low)
 *   PC12 LED STA     (active low)
 *   PB15 USART1_TXD  CDC bridge
 *   PA8  USART1_RXD  CDC bridge
 *   PB6  USBHS UD-
 *   PB7  USBHS UD+
 *
 * SWD is bit-banged from GPIO registers: the default frame is emitted by the
 * assembly engine in App/SWD_GPIO_Fast.S, and unusual DAP_SWD_Configure
 * values fall back to the C engine in App/SW_DP_GPIO.c.  SPI1 is no longer
 * used for SWD.
 */

#ifndef __DAP_CONFIG_H__
#define __DAP_CONFIG_H__

#include "ch32v30x.h"

/** @name 编译器属性宏兜底
 *  CMSIS-DAP 核心源码要用这些名字；本工程不包含 CMSIS core 头，故在此补全，
 *  且都用 #ifndef 保护，避免与将来引入的 CMSIS 头冲突。
 *  @{ */
#ifndef __STATIC_INLINE
#define __STATIC_INLINE static inline
#endif
#ifndef __STATIC_FORCEINLINE
#define __STATIC_FORCEINLINE __attribute__((always_inline)) static inline
#endif
#ifndef __WEAK
#define __WEAK __attribute__((weak))
#endif
#ifndef __NOP
#define __NOP() __asm volatile("nop")
#endif
/** @} */

/* ======================================================================= */
/* Debug Unit information                                                  */
/* ======================================================================= */

/// Processor clock of the MCU used in the Debug Unit (Hz).
#define CPU_CLOCK               192000000U

/// Processor cycles required for one I/O port write.
#define IO_PORT_WRITE_CYCLES    2U

/// SWD available.
#define DAP_SWD                 1

/// JTAG available.
///
/// JTAG shares the SWD wires for TCK (PA5) and TMS (PA7) and adds TDI (PC3)
/// and TDO (PA4).  Unlike SWD it cannot use the SPI shift engine at all: TMS
/// and TDI need an arbitrary level on every single clock, not an 8-bit frame,
/// so the whole thing is bit banged -- see App/JTAG_DP.c.
///
/// Cost of enabling it, measured at -Os on this build:
///   FLASH  18560 B -> 27472 B   (+8912 B, 14.16% -> 20.96% of 128 KB)
///   RAM    13576 B -> 13620 B   (+44 B, the DAP_Data.jtag_dev arrays)
/// Most of the flash is the bit-bang clock loop: PIN_DELAY_SLOW() is
/// __STATIC_FORCEINLINE and is instantiated at every TCK edge in the four
/// generated bodies (IR and Transfer, fast and slow).
/// The SWD path is untouched; the only interaction is that PORT_JTAG_SETUP()
/// reprograms PA5/PA7 and therefore has to invalidate the SWD engine's cached
/// pin mode.
#define DAP_JTAG                1

/// Maximum number of JTAG devices on the scan chain.
///
/// 8 is the CMSIS-DAP reference default and leaves room for realistic chains.
/// `DAP_JTAG_Configure` is clamped to this value in DAP/Source/DAP.c, because
/// upstream indexes the ir_length[]/ir_before[]/ir_after[] arrays with whatever
/// count the host sent -- and jtag_dev is the LAST member of DAP_Data, so an
/// over-large count writes past the end of the structure.
#define DAP_JTAG_DEV_CNT        8U

/// Default Debug Port: 1 = SWD, 2 = JTAG.
#define DAP_DEFAULT_PORT        1U

/// Default SWD clock. The host overrides this with DAP_SWJ_Clock.
#define DAP_DEFAULT_SWJ_CLOCK   5000000U

/// Maximum packet size: 512 matches the USB HS bulk max packet size.
#define DAP_PACKET_SIZE         512U

/// Number of packet buffers. 4 x 512 x 2 (req+resp) = 4 KB of RAM.
#define DAP_PACKET_COUNT        4U

/// SWO trace not available in v1.
#define SWO_UART                0
#define SWO_UART_DRIVER         0
#define SWO_UART_MAX_BAUDRATE   10000000U
#define SWO_MANCHESTER          0
#define SWO_BUFFER_SIZE         4096U
#define SWO_STREAM              0

/* ======================================================================= */
/* Timestamp                                                               */
/*                                                                         */
/* TIMESTAMP_CLOCK stays 0: we do not advertise (nor report) a timestamp    */
/* clock, so the host never sees a timestamp value -- DAP_Info F1 is not    */
/* sent and capability bit 5 stays clear.                                  */
/*                                                                         */
/* TIMESTAMP_GET() must nevertheless return a **monotonic advancing**       */
/* counter, because even with TIMESTAMP_CLOCK == 0 the value is used as a   */
/* timeout base: DAP_SWJ_Pins computes `wait = 1U` and then loops until     */
/* `TIMESTAMP_GET() - timestamp >= 1`, and Transfer stores it when the host  */
/* sets DAP_TRANSFER_TIMESTAMP.  A constant would spin that loop forever.   */
/*                                                                         */
/* The original body was `csrr %0, mcycle`, which is WRONG on this part:    */
/* the QingKe core does not implement the mcycle CSR, so every such read     */
/* raised an illegal-instruction exception.  A host could reach it two ways: */
/*   - DAP_SWJ_Pins (0x10) with a non-zero wait, and                        */
/*   - any Transfer request with the DAP_TRANSFER_TIMESTAMP bit set,        */
/* both of which hung the probe.  Do not put mcycle back.                   */
/*                                                                         */
/* Instead we borrow TIM2, which App/led.c already runs free-running at     */
/* LED_TICK_HZ = 100 kHz (board_init() -> led_init() starts it before USB   */
/* is up).  That gives a 10 us tick wrapping every 655 ms -- ample for the  */
/* `wait = 1U` timeout above, and the unsigned subtraction is wrap-safe.    */
/*                                                                         */
/* If TIMESTAMP_CLOCK is ever set non-zero, the 3 s clamp in DAP_SWJ_Pins   */
/* would exceed the 655 ms wrap and the reported clock would have to match  */
/* LED_TICK_HZ; make that a conscious decision, hence the #error.           */
/* ======================================================================= */

#define TIMESTAMP_CLOCK         0U

#if (TIMESTAMP_CLOCK != 0U)
#error "TIMESTAMP_GET() counts at LED_TICK_HZ (100 kHz) and wraps every 655 ms; revisit App/DAP_config.h and App/led.c before advertising a timestamp clock"
#endif

/**
 * @brief  读回单调递增的时间戳计数（借用 TIM2->CNT，10 us 一拍）。
 * @return 当前计数值；无符号回绕安全，每 655 ms 绕一圈。
 * @note   即使 TIMESTAMP_CLOCK 为 0，该值仍被 DAP_SWJ_Pins 当作超时基准使用，
 *         所以必须真在走。**不能**换回 mcycle 等 CSR：QingKe 核未实现，
 *         读它会触发非法指令异常并挂死探针，详见上方 Timestamp 段。
 */
__STATIC_INLINE uint32_t TIMESTAMP_GET(void)
{
    return (uint32_t)TIM2->CNT;
}

/// UART COM port bridge: implemented separately in App/usb2uart.c, which owns
/// the CDC interface and the CherryRB rings.  The DAP core's own UART command
/// set stays disabled, so this reports 0.
#define DAP_UART                0
#define DAP_UART_DRIVER         1
#define DAP_UART_RX_BUFFER_SIZE 1024U
#define DAP_UART_TX_BUFFER_SIZE 1024U
#define DAP_UART_USB_COM_PORT   0

/// The Debug Unit is not fixed to a known target device.
#define TARGET_FIXED            0

/// Clock generation: consumed by DAP.h / DAP.c for the (overridden) default
/// Set_Clock_Delay.  MAX_SWJ_CLOCK itself is defined by DAP.c.
///
/// [HS-DAPLink] **这两个宏在 DAP/Include/DAP.h 里还有一份 `#ifndef` 的默认定义
/// （DELAY_SLOW_CYCLES=3 / DELAY_FAST_CYCLES=0）。改那一份不会有任何效果** ——
/// 本文件先被 include，把两个宏都定义掉了，DAP.h 的 `#ifndef` 分支永远不成立。
///
/// 这不是猜测：实测过。只改 DAP.h 那份，得到的 bin 与改前**逐字节相同**。
/// 换句话说，"改了没反应"这件事在这里**不会报错、不会有警告**，只能靠比哈希发现。
///
/// 所以：**要调时钟只改本文件这两行。** DAP.h 那份是上游 API 的兼容默认值，
/// 保留是为了让 DAP.h 单独被 include 时也能编译。
#define DELAY_SLOW_CYCLES       3U
#define DELAY_FAST_CYCLES       3U

/* ======================================================================= */
/* Identification strings                                                  */
/* ======================================================================= */

/** @name 探针身份字符串
 *  每个函数把字符串拷进 CMSIS-DAP 给的缓冲，并返回**含结尾 '\0' 的字节数**，
 *  该返回值就是 DAP_Info 要回给主机的长度。
 *  @{ */

/**
 * @brief  厂商名。
 * @param  str  输出缓冲，由调用方保证足够大。
 * @return 写入的字节数（含结尾 '\0'）。
 */
__STATIC_INLINE uint8_t DAP_GetVendorString(char *str)
{
    const char *s = "HexaSilicon";
    uint8_t n = 0;
    while (s[n] != '\0') { str[n] = s[n]; n++; }
    str[n] = '\0';
    return (uint8_t)(n + 1U);
}

/**
 * @brief  产品名。
 * @param  str  输出缓冲。
 * @return 写入的字节数（含结尾 '\0'）。
 */
__STATIC_INLINE uint8_t DAP_GetProductString(char *str)
{
    const char *s = "HexaSiLink CMSIS-DAP";
    uint8_t n = 0;
    while (s[n] != '\0') { str[n] = s[n]; n++; }
    str[n] = '\0';
    return (uint8_t)(n + 1U);
}

/**
 * @brief  探针串号的取值来源。
 * @return 诊断字符串；一切正常时返回 NULL，此时串号回退为 "0000HS01"。
 *
 * Probe serial number.  App/SW_DP_GPIO.c also exposes a fault reporter on this
 * channel: when the SPI SWD engine has actually stalled, or when a receive
 * phase sampled a line that should have been idle, the string becomes
 * "STG=xx STATR=xxxx CTLR1=xxxx PH=x PF=n" instead.  It is dormant while
 * everything is healthy, so probe identity is unaffected in normal use.
 * Returns NULL while everything is healthy. */
extern const char *swd_diag_string(void);

/**
 * @brief  探针串号字符串。
 * @param  str  输出缓冲。
 * @return 写入的字节数（含结尾 '\0'）。
 * @note   正常返回固定串 "0000HS01"；只有 SWD 引擎故障时才改报诊断串，
 *         见 swd_diag_string()。
 */
__STATIC_INLINE uint8_t DAP_GetSerNumString(char *str)
{
    const char *s = swd_diag_string();

    if (s == 0) {
        s = "0000HS01";
    }

    {
        uint8_t n = 0;
        while (s[n] != '\0') { str[n] = s[n]; n++; }
        str[n] = '\0';
        return (uint8_t)(n + 1U);
    }
}

/** @brief 目标器件厂商串：本探针一律不报告（TARGET_FIXED == 0）。 @param str 未使用。 @return 恒为 0。 */
__STATIC_INLINE uint8_t DAP_GetTargetDeviceVendorString(char *str) { (void)str; return (0U); }
/** @brief 目标器件名串：不报告。 @param str 未使用。 @return 恒为 0。 */
__STATIC_INLINE uint8_t DAP_GetTargetDeviceNameString(char *str)   { (void)str; return (0U); }
/** @brief 目标板厂商串：不报告。 @param str 未使用。 @return 恒为 0。 */
__STATIC_INLINE uint8_t DAP_GetTargetBoardVendorString(char *str)  { (void)str; return (0U); }
/** @brief 目标板名串：不报告。 @param str 未使用。 @return 恒为 0。 */
__STATIC_INLINE uint8_t DAP_GetTargetBoardNameString(char *str)    { (void)str; return (0U); }

/**
 * @brief  固件版本字符串，对应 DAP_Info 的 FW version 项。
 * @param  str  输出缓冲。
 * @return 写入的字节数（含结尾 '\0'）。
 *
 * [HS-DAPLink] 这个字符串**带构建标记**，唯一目的是"烧完能确认烧的是哪一版"：
 * `python tools/dap_probe_test.py` 会把它打出来。调试期连烧几个 bin 之后，
 * 没有版本号根本分不清在跑哪个 —— 这一轮就是靠它才敢下判断。
 *
 *   默认          "1.1.4"    正式构建（热路径 -O2 + 写相打包提前 + LTO）
 *   FW_VER_TAG_B  "1.1.3b"   对照构建（idle 切换优化也关，等价 v1.0.2 收尾）
 *   FW_VER_TAG_P  "1.1.4p"   打点构建（`-DSWD_PROFILE=1`，用来量每笔传输的分段耗时）
 */
#if defined(FW_VER_TAG_B) && (FW_VER_TAG_B != 0)
#define DAP_FW_VERSION_STR  "1.1.0b"
#else
#define DAP_FW_VERSION_STR  "1.2.0"
#endif

__STATIC_INLINE uint8_t DAP_GetProductFirmwareVersionString(char *str)
{
    const char *s = DAP_FW_VERSION_STR;
    uint8_t n = 0;

    while (s[n] != '\0') { str[n] = s[n]; n++; }
    str[n] = '\0';
    return (uint8_t)(n + 1U);
}

/** @} */

/* ======================================================================= */
/* Low level pin / port control                                            */
/* ======================================================================= */

/** @name GPIO 配置 nibble（CFGLR 每 4 bit 描述 PA0..PA7 中的一个引脚）
 *  与 STM32F1 同构：CNF[1:0] 在高位、MODE[1:0] 在低位，MODE=11 才表示 50 MHz 输出。
 *  @{ */
/* --- GPIOA configuration nibbles (CFGLR covers PA0..PA7) --- */
#define PA4_NIB_SHIFT       16
#define PA5_NIB_SHIFT       20
#define PA6_NIB_SHIFT       24
#define PA7_NIB_SHIFT       28

#define GPIO_MODE_IN_FLOAT  0x4U    /* CNF=01 MODE=00 : input floating      */
#define GPIO_MODE_IN_PU     0x8U    /* CNF=10 MODE=00 : input pull-up/down  */
#define GPIO_MODE_OUT_PP    0x3U    /* CNF=00 MODE=11 : output push-pull 50M*/
#define GPIO_MODE_OUT_OD    0x7U    /* CNF=01 MODE=11 : output open-drain50M*/
#define GPIO_MODE_AF_PP     0xBU    /* CNF=10 MODE=11 : AF push-pull 50M    */

#define GPIOA_CFGLR_CLEAR(shift)  (~(0xFU << (shift)))
#define GPIOA_CFGLR_VALUE(v, shift) ((uint32_t)(v) << (shift))
/** @} */

/** @name DAP 占用的端口/位号
 *  与文件头的引脚表一一对应。注意 PA7(SWDIO) 与 PA6(SWDIO_SENSE) 是**同一根线**：
 *  PA7 经 1T45 驱动/接收，PA6 永远做输入，用来回读目标侧真实电平；
 *  PB10 控制 1T45 方向。
 *  @{ */
/* Port pins used by the DAP */
#define PIN_SWCLK_PORT      GPIOA
#define PIN_SWCLK_BIT       5U
#define PIN_SWDIO_PORT      GPIOA
#define PIN_SWDIO_BIT       7U          /* 1T45 A side                     */
#define PIN_SWDIO_SENSE_PORT GPIOA
#define PIN_SWDIO_SENSE_BIT 6U          /* 1T45 B side, always an input    */
#define PIN_SWDIR_PORT      GPIOB
#define PIN_SWDIR_BIT       10U         /* 1T45 DIR, 1 = probe drives      */
#define PIN_TDI_PORT        GPIOC
#define PIN_TDI_BIT         3U
#define PIN_TDO_PORT        GPIOA
#define PIN_TDO_BIT         4U
#define PIN_NRESET_PORT     GPIOC
#define PIN_NRESET_BIT      2U

#define PIN_LED_ACT_PORT    GPIOC
#define PIN_LED_ACT_BIT     11U
#define PIN_LED_STA_PORT    GPIOC
#define PIN_LED_STA_BIT     12U
/** @} */

/** @brief 无条件把 PA5/PA7 切成推挽输出，并把 1T45 方向设为探针驱动。
 *
 * Called once at the start of every JTAG operation by App/JTAG_DP.c, which then
 * drives the pins with the JTAG_PIN_* macros below and never pays a per-edge
 * "check + maybe switch" call.  SWD no longer has a cached wiring mode: the
 * engine owns PA5/PA7 and PB10 and switches them only at phase boundaries. */
void swd_pins_force_gpio(void);

/** @brief 探针接管 SWDIO（PA7 输出 + DIR=drive），供 DAP_SWJ_Pins/序列使用。 */
void PIN_SWDIO_OUT_ENABLE_C(void);
/** @brief 释放 SWDIO（PA7 输入上拉 + DIR=release）。 */
void PIN_SWDIO_OUT_DISABLE_C(void);

/**
 * @brief  经端口置位寄存器置高一个引脚（免读改写，快）。
 * @param  port_bshr  端口的 BSHR/BSRR 寄存器地址。
 * @param  bit        引脚位号。
 */
__STATIC_FORCEINLINE void gpio_set(uint32_t port_bshr, uint32_t bit)
{
    *(volatile uint32_t *)port_bshr = (1U << bit);
}

/* -------- SWCLK / TCK -------- */
/** @brief 回读 SWCLK/TCK 引脚电平。 @return 0 或 1。 */
__STATIC_FORCEINLINE uint32_t PIN_SWCLK_TCK_IN(void)
{
    return (PIN_SWCLK_PORT->INDR >> PIN_SWCLK_BIT) & 1U;
}
/** @brief 驱动 SWCLK/TCK 为高。 */
__STATIC_FORCEINLINE void PIN_SWCLK_TCK_SET(void)
{
    PIN_SWCLK_PORT->BSHR = (1U << PIN_SWCLK_BIT);
}
/** @brief 驱动 SWCLK/TCK 为低。JTAG 靠 CLR->SET 产生一个 TCK 周期。 */
__STATIC_FORCEINLINE void PIN_SWCLK_TCK_CLR(void)
{
    PIN_SWCLK_PORT->BCR = (1U << PIN_SWCLK_BIT);
}

/* -------- SWDIO / TMS -------- */
/** @brief 回读 SWDIO/TMS 电平（走 PA6 那路专用输入，见文件头引脚表）。 @return 0 或 1。 */
__STATIC_FORCEINLINE uint32_t PIN_SWDIO_TMS_IN(void)
{
    return (PIN_SWDIO_SENSE_PORT->INDR >> PIN_SWDIO_SENSE_BIT) & 1U;
}
/** @brief 驱动 SWDIO/TMS 为高，并确保 PA7 是输出、方向为探针驱动。 */
__STATIC_FORCEINLINE void PIN_SWDIO_TMS_SET(void)
{
    PIN_SWDIO_OUT_ENABLE_C();
    PIN_SWDIO_PORT->BSHR = (1U << PIN_SWDIO_BIT);
}
/** @brief 驱动 SWDIO/TMS 为低，并确保 PA7 是输出、方向为探针驱动。 */
__STATIC_FORCEINLINE void PIN_SWDIO_TMS_CLR(void)
{
    PIN_SWDIO_OUT_ENABLE_C();
    PIN_SWDIO_PORT->BCR = (1U << PIN_SWDIO_BIT);
}

/* -------- JTAG-only fast TCK/TMS drivers -------- */
/** @name JTAG 专用快速引脚驱动（不做接线切换）
 *
 * 只给 App/JTAG_DP.c 的位拆循环用。JTAG 引擎全程纯 GPIO，PA5/PA7 一旦被
 * swd_pins_force_gpio() 切成推挽输出，在一次 JTAG 操作里就再也不会变；这里
 * 直接写端口寄存器，避免每个 TCK 周期都走一次跨编译单元的模式检查。
 *
 * 前提（由调用方保证，见 App/JTAG_DP.c）：进入每个 JTAG 操作时引脚已在输出。
 *
 * @{ */
#define JTAG_PIN_TCK_SET()  (PIN_SWCLK_PORT->BSHR = (1U << PIN_SWCLK_BIT))
#define JTAG_PIN_TCK_CLR()  (PIN_SWCLK_PORT->BCR  = (1U << PIN_SWCLK_BIT))
#define JTAG_PIN_TMS_SET()  (PIN_SWDIO_PORT->BSHR = (1U << PIN_SWDIO_BIT))
#define JTAG_PIN_TMS_CLR()  (PIN_SWDIO_PORT->BCR  = (1U << PIN_SWDIO_BIT))
/** @} */

/* -------- SWDIO dedicated access (SWD mode) -------- */
/** @brief 回读 SWDIO 电平。 @return 0 或 1。 */
__STATIC_FORCEINLINE uint32_t PIN_SWDIO_IN(void)
{
    return (PIN_SWDIO_SENSE_PORT->INDR >> PIN_SWDIO_SENSE_BIT) & 1U;
}
/** @brief 驱动 SWDIO 输出给定电平。 @param bit 非 0 即输出高。 */
__STATIC_FORCEINLINE void PIN_SWDIO_OUT(uint32_t bit)
{
    if (bit & 1U) {
        PIN_SWDIO_PORT->BSHR = (1U << PIN_SWDIO_BIT);
    } else {
        PIN_SWDIO_PORT->BCR = (1U << PIN_SWDIO_BIT);
    }
}
/** @brief 探针接管 SWDIO：PA7 切输出，1T45 DIR = drive。 */
__STATIC_FORCEINLINE void PIN_SWDIO_OUT_ENABLE(void)
{
    PIN_SWDIO_OUT_ENABLE_C();
}
/** @brief 释放 SWDIO：PA7 上拉输入，1T45 DIR = release。 */
__STATIC_FORCEINLINE void PIN_SWDIO_OUT_DISABLE(void)
{
    PIN_SWDIO_OUT_DISABLE_C();
}

/* -------- TDI -------- */
/** @brief 回读 TDI 引脚电平（TDI 只输出，此处仅供诊断）。 @return 0 或 1。 */
__STATIC_FORCEINLINE uint32_t PIN_TDI_IN(void)
{
    return (PIN_TDI_PORT->INDR >> PIN_TDI_BIT) & 1U;
}
/** @brief 驱动 TDI 输出给定电平（JTAG 数据入目标方向）。 @param bit 非 0 即输出高。 */
__STATIC_FORCEINLINE void PIN_TDI_OUT(uint32_t bit)
{
    if (bit & 1U) {
        PIN_TDI_PORT->BSHR = (1U << PIN_TDI_BIT);
    } else {
        PIN_TDI_PORT->BCR = (1U << PIN_TDI_BIT);
    }
}

/* -------- TDO -------- */
/** @brief 回读 TDO 电平（目标 -> 探针方向），须在 TCK 低电平期间采。 @return 0 或 1。 */
__STATIC_FORCEINLINE uint32_t PIN_TDO_IN(void)
{
    return (PIN_TDO_PORT->INDR >> PIN_TDO_BIT) & 1U;
}

/* -------- nTRST : not routed on this board -------- */
/** @brief nTRST 未引出，恒读为 1（不作用）。 @return 恒为 1。 */
__STATIC_FORCEINLINE uint32_t PIN_nTRST_IN(void)  { return (1U); }
/** @brief nTRST 未引出，空实现。 @param bit 忽略。 */
__STATIC_FORCEINLINE void     PIN_nTRST_OUT(uint32_t bit) { (void)bit; }

/* ======================================================================= */
/* Bit-bang delay                                                          */
/*                                                                         */
/* Used only by the JTAG engine (App/JTAG_DP.c).  PIN_DELAY_SLOW(d) spins d  */
/* volatile iterations, i.e. one delay unit per half JTAG clock period.     */
/*                                                                         */
/* The value comes from DAP_Data.clock_delay, which Set_Clock_Delay() in    */
/* App/SW_DP_GPIO.c computes for the SWD hand-clocked phases.  That model is */
/* fitted to the SWD bit loop, not to the JTAG one, so **the JTAG clock     */
/* only tracks the requested value roughly** -- it scales in the right      */
/* direction but the absolute rate is not calibrated.  Pick a conservative  */
/* DAP_SWJ_Clock when driving JTAG; there is nothing in the firmware that   */
/* will stop you from asking for more than a bit-banged loop can deliver.   */
/*                                                                         */
/* PIN_DELAY_SLOW() and PIN_DELAY_FAST() are deliberately NOT defined here: */
/* DAP.h already provides both as __STATIC_FORCEINLINE functions, and a     */
/* macro of the same name would collide with those definitions at their     */
/* point of declaration.  PIN_DELAY_FAST() with DELAY_FAST_CYCLES == 0 is   */
/* the CMSIS-DAP convention for "the host asked for a clock above what this  */
/* probe can honour, so run flat out".                                     */
/* ======================================================================= */

/* -------- nRESET -------- */
/** @brief 回读 nRESET 状态，CMSIS-DAP 语义：1 = 已释放，0 = 目标在复位。
 *
 *  PC2 驱动 NMOS 栅极（栅极高 = 目标 NRST 被拉低），读回来的是栅极电平，
 *  所以这里必须反相：DAP_SWJ_Pins 会拿它和主机请求的电平做比较/回报。 */
__STATIC_FORCEINLINE uint32_t PIN_nRESET_IN(void)
{
    return ((PIN_NRESET_PORT->INDR >> PIN_NRESET_BIT) & 1U) ^ 1U;
}
/**
 * @brief  在 nRESET 下降沿额外补一次目标软复位（本项目扩展，默认开启）。
 *
 * 拉低 nRESET 时顺带补一次 SWD 软复位。
 *
 * 起因：Keil 的「Reset and Run」只用 `DAP_SWJ_Pins` 脉冲 nRESET，既不发
 * `DAP_ResetTarget`(0x0A) 也不写 AIRCR（本探针实测一次完整下载 11300 个包里
 * 0x0A 出现 0 次），所以没接复位线的探针在 Keil 下就是"下载完不跑"。
 * 出处：whycan.com/t_7612.html（同一问题与解法）、ARMmbed/DAPLink#166。
 * 参考实现：CherryDAP 的 HSLink Pro（同为 CH32V305 系）在
 * `PIN_nRESET_OUT` 的 assert 分支里调 `software_reset()`。
 *
 * 与那篇帖子有一处**有意不同**：帖子把引脚驱动整个换掉了，本实现引脚照常
 * 驱动 —— 接了线由它兜底，没接线才靠这次软复位，二者不冲突。
 * 只想要引脚复位、不要这个副作用，把下面这个开关改成 0 即可。
 *
 * 实现见 App/SW_DP_GPIO.c 的 TargetNResetAssertHook()：SWD / JTAG 两个口都
 * 按当前 DAP_Data.debug_port 分流，且只在下降沿做一次。
 * 其中 JTAG 那一路（JTAG_ResetTarget）**未在真 JTAG 目标上验证过**。 */
#ifndef DAP_nRESET_ALSO_SOFT_RESET
#define DAP_nRESET_ALSO_SOFT_RESET   1
#endif

/** @brief nRESET 拉低钩子（由 PIN_nRESET_OUT 在 assert 分支调用）。 */
extern void TargetNResetAssertHook(void);
/** @brief nRESET 释放钩子（由 PIN_nRESET_OUT 在 release 分支调用）。 */
extern void TargetNResetReleaseHook(void);

#if (DAP_JTAG != 0)
/** @brief JTAG 口的目标软复位：经 JTAG-DP 的 AHB-AP 写 AIRCR.SYSRESETREQ。
 *  @return 1 表示写 AIRCR 那一发已发出，0 表示 DP/AP 访问失败。 */
extern uint8_t JTAG_ResetTarget(void);
#endif

/**
 * @brief  驱动 nRESET 引脚，并按需触发上面那个软复位副作用。
 * @param  bit  非 0 = 释放；0 = 让目标进入复位。
 * @note   PC2 推挽驱动 NMOS 栅极：**高 = 拉低目标 NRST**。
 */
__STATIC_FORCEINLINE void PIN_nRESET_OUT(uint32_t bit)
{
    if (bit & 1U) {
        PIN_NRESET_PORT->BCR = (1U << PIN_NRESET_BIT);    /* release (gate low)          */
#if (DAP_nRESET_ALSO_SOFT_RESET != 0)
        TargetNResetReleaseHook();
#endif
    } else {
        PIN_NRESET_PORT->BSHR = (1U << PIN_NRESET_BIT);   /* assert  (gate high -> NMOS)  */
#if (DAP_nRESET_ALSO_SOFT_RESET != 0)
        TargetNResetAssertHook();
#endif
    }
}


/* ======================================================================= */
/* Status LEDs -- CMSIS-DAP macros are NO-OPS on this board                */
/*                                                                         */
/* These two macros are what the CMSIS-DAP core calls from DAP_HostStatus: */
/*                                                                         */
/*   LED_CONNECTED_OUT(v)  "a host debugger is attached to this probe"     */
/*   LED_RUNNING_OUT(v)    "the target is running"                         */
/*                                                                         */
/* This board's two LEDs are wired as the usual DAPLink pair, so they get  */
/* the DAPLink meanings instead, and App/led.c owns them:                  */
/*                                                                         */
/*   PC12 "STA"  DAPLink ready -- lit once the host has configured the     */
/*               USB device, dark if the probe is not up                   */
/*   PC11 "ACT"  data activity -- blinks while SWD or CDC traffic moves,   */
/*               dark when the link is idle                                */
/*                                                                         */
/* Letting DAP_HostStatus also drive them would give one LED two drivers   */
/* with different meanings, and the host's view ("a session is open") is   */
/* not what these two LEDs are for.  The probe still answers DAP_HostStatus */
/* successfully; it just does not act on it.                              */
/*                                                                         */
/* To restore strict CMSIS-DAP LED behaviour: delete these no-ops, put back */
/* the led_sta()/led_act() body, and drop the led_* calls in App/led.c.    */
/* ======================================================================= */

/**
 * @brief  CMSIS-DAP "主机已连接" LED：本板为空实现。
 * @param  bit  忽略。
 * @note   两个 LED 改由 App/led.c 按 DAPLink 含义驱动，理由见上方说明块。
 */
__STATIC_INLINE void LED_CONNECTED_OUT(uint32_t bit) { (void)bit; }
/**
 * @brief  CMSIS-DAP "目标在运行" LED：本板为空实现。
 * @param  bit  忽略。
 */
__STATIC_INLINE void LED_RUNNING_OUT(uint32_t bit)   { (void)bit; }

/* ======================================================================= */
/* Initialisation                                                          */
/* ======================================================================= */

/**
 * @brief  空实现；引脚初始化只在 board_init() 里做一次。
 *
 * Called from DAP_Setup(). Pin init is done once in board_init().
 */
__STATIC_INLINE void DAP_SETUP(void)
{
    ;
}

/**
 * @brief 目标复位，DAP_ResetTarget(命令 0x0A) 用它。
 * @return 0 - 复位序列已执行；1 - 无法复位。
 *
 * Target reset, used by DAP_ResetTarget (command 0x0A).
 *
 * NOT a no-op, and deliberately not inline here: DAP.c hands this function's
 * return value straight to the host as "did the reset succeed", so a stub that
 * returns 0 while doing nothing makes the probe silently lie.  Hosts that
 * implement "reset and run after download" through 0x0A then never reset the
 * target -- which is exactly the "downloaded but the new firmware does not
 * run" symptom.
 *
 * Implemented in App/SW_DP_GPIO.c because it needs the SWD engine.
 *
 *   return: 0 - reset sequence performed, 1 - could not reset
 */
uint8_t RESET_TARGET(void);

/* Provided by App/SW_DP_GPIO.c */
/** @brief 切到 SWD 口：PA5/PA7 输出、PA6 上拉输入、PB10 方向。 */
void PORT_SWD_SETUP(void);
/** @brief 切到 JTAG 口：重配 PA5/PA7 为 GPIO 并初始化 TDI/TDO。 */
void PORT_JTAG_SETUP(void);
/** @brief 关闭端口：所有 DAP 引脚回到不影响目标的状态。 */
void PORT_OFF(void);

#endif /* __DAP_CONFIG_H__ */
