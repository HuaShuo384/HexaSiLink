/**
 * @file    SW_DP_GPIO.c
 * @brief   SWD 引擎：默认帧走 App/SWD_GPIO_Fast.S 的 GPIO 汇编快路径，其它
 *          配置（turnaround != 1 / data_phase / idle_cycles）走本文件的 C
 *          位拆慢路径。
 *
 * Board wiring (2026-11 1T45 revision):
 *   PA5  SWCLK       output
 *   PA7  SWDO        1T45 A side, output when the probe drives
 *   PA6  SWDI        1T45 B side, always an input
 *   PB10 SWDIO_DIR   1T45 direction, 1 = probe -> target
 *
 * The previous engine clocked the wire out of SPI1.  That kept the CPU out of
 * the shift loop but paid a large fixed cost per transfer (pad swaps, SPI
 * status polling, a 5-byte packed write frame).  The assembly engine emits the
 * default 46-bit frame directly from GPIO registers and removes all of that.
 *
 * The fast path is used for the frame shape every mainstream host uses
 * (turnaround 1, no forced data phase); idle cycles are appended in C.  Every
 * other configuration is handled by swd_slow_transfer(), which follows ARM's
 * reference SW_DP.c clock for clock, so unusual DAP_SWD_Configure values stay
 * correct.
 */

#include "ch32v30x.h"
#include "DAP_config.h"
#include "DAP.h"

/* ----------------------------------------------------------------------- */
/* Tunables                                                                */
/* ----------------------------------------------------------------------- */

/** @name 时钟模型
 *  @{ */
/* Requests at or above this use the assembly engine (which runs at its own
 * loop rate).  Lower requests use the timed C engine so a target on a long or
 * slow cable still gets a clock it can follow. */
#define SWD_FAST_MIN_CLOCK   8000000u

/* Half-bit cost of the C engine, in CPU cycles.  Same model as the previous
 * driver: two GPIO stores plus loop entry, and one turn of the nop loop.  The
 * result is rounded up so the generated clock is never faster than requested. */
#define SWD_GPIO_FIXED       10u
#define SWD_GPIO_LOOP         4u

/* Same idea for the assembly loop: fixed work per half bit, then one turn of
 * its nop loop.  Rounding up keeps the generated clock at or below the
 * request.  Requests above SWD_FAST_MAX_CLOCK all map to the zero-delay loop;
 * the engine's real ceiling is set by the GPIO loop and the 1T45, not by this
 * number. */
#define SWD_FAST_FIXED        6u
#define SWD_FAST_LOOP         4u
#define SWD_FAST_MAX_CLOCK    24000000u

/* Reset/bring-up transfers are deliberately slow: the first AP access after
 * a target reset is exactly where a marginal clock hurts most. */
#define SWD_RESET_MIN_DELAY  16u
/** @} */

/* ----------------------------------------------------------------------- */
/* Fast engine (assembly)                                                  */
/* ----------------------------------------------------------------------- */

extern uint8_t SWD_Read_GPIO_ASM (uint32_t header, uint32_t *data,
                                  uint32_t cfglr_out, uint32_t cfglr_in,
                                  uint32_t half_delay);
extern uint8_t SWD_Write_GPIO_ASM(uint32_t header, uint32_t data,
                                  uint32_t cfglr_out, uint32_t cfglr_in,
                                  uint32_t half_delay);
extern uint32_t SWD_ReadData32_ASM(uint32_t *data, uint32_t half_delay);
extern void     SWD_WriteData32_ASM(uint32_t data, uint32_t half_delay);
extern uint8_t  SWD_ReadBlock_GPIO_ASM (uint32_t header, uint8_t *out,
                                        uint32_t cfglr_out, uint32_t cfglr_in,
                                        uint32_t half_delay, uint32_t count,
                                        uint32_t *done);
extern uint8_t  SWD_WriteBlock_GPIO_ASM(uint32_t header, const uint8_t *in,
                                        uint32_t cfglr_out, uint32_t cfglr_in,
                                        uint32_t half_delay, uint32_t count,
                                        uint32_t *done);

/* ----------------------------------------------------------------------- */
/* State                                                                   */
/* ----------------------------------------------------------------------- */

static uint32_t swd_cfglr_out;      /* PA4..PA7 with PA7 output */
static uint32_t swd_cfglr_in;       /* PA4..PA7 with PA7 input pull-up */
static uint32_t swd_gpio_d;         /* C engine half-bit delay */
static uint32_t swd_fast_d;         /* assembly engine half-bit delay */
static uint8_t  swd_fast_enabled;
/* Use the assembly 32-bit data phase inside the C frame at lower clocks.
 * Header/ACK/turnaround stay in C there, so the frame is still bit-exact for
 * non-default turnaround/data_phase values. */
static uint8_t  swd_asm_data = 1u;

/* 0 = line released, 1 = probe drives, 0xFF = unknown (SWJ_Pins touched it). */
static uint8_t  swd_line_drive_state = 0xFFu;

/* Header cache: the low nibble of a request is constant across a block. */
static uint32_t swd_header_nib = 0xFFFFFFFFu;
static uint8_t  swd_header_byte;

/* ----------------------------------------------------------------------- */
/* Pin handling                                                            */
/* ----------------------------------------------------------------------- */

#define SWDIR_CFG_SHIFT  ((PIN_SWDIR_BIT - 8U) * 4U)

/** @brief 把 SWDIO 方向脚设为“探针驱动”（1T45 A -> B）。 */
static inline void swd_dir_drive(void)
{
    GPIOB->BSHR = (1U << PIN_SWDIR_BIT);
}

/** @brief 把 SWDIO 方向脚设为“目标驱动”（1T45 B -> A）。 */
static inline void swd_dir_release(void)
{
    GPIOB->BCR = (1U << PIN_SWDIR_BIT);
}

/** @brief 探针接管 SWDIO：先置输出锁存高，再把 PA7 切成输出，最后翻方向。 */
static inline void swd_line_drive(void)
{
    GPIOA->BSHR = (1U << PIN_SWDIO_BIT);
    GPIOA->CFGLR = swd_cfglr_out;
    swd_dir_drive();
    swd_line_drive_state = 1u;
}

/** @brief 释放 SWDIO：先置上拉锁存，再切 PA7 输入，最后翻方向。 */
static inline void swd_line_release(void)
{
    GPIOA->BSHR = (1U << PIN_SWDIO_BIT);
    GPIOA->CFGLR = swd_cfglr_in;
    swd_dir_release();
    swd_line_drive_state = 0u;
}

static inline void swd_ensure_drive(void)
{
    if (swd_line_drive_state != 1u) {
        swd_line_drive();
    }
}

static inline void swd_clk_pulse(uint32_t d);

/* Idle cycles after an OK/ERROR frame: SWDIO low, clock N times, then high. */
static inline void swd_idle_run(uint32_t n, uint32_t d)
{
    if (n != 0u) {
        GPIOA->BCR = (1U << PIN_SWDIO_BIT);
        while (n--) {
            swd_clk_pulse(d);
        }
        GPIOA->BSHR = (1U << PIN_SWDIO_BIT);
    }
}

/* DAP_core / CMSIS-DAP reference entry points. */
void swd_pins_force_gpio(void);

void PIN_SWDIO_OUT_ENABLE_C(void)
{
    swd_line_drive();
}

void PIN_SWDIO_OUT_DISABLE_C(void)
{
    swd_line_release();
}

/**
 * @brief 无条件把 PA5/PA7 切成推挽输出，并把 1T45 方向设为探针驱动。
 * @note  JTAG 每个操作开头调用一次；它全程纯 GPIO，进入后接线不再变化。
 */
void swd_pins_force_gpio(void)
{
    uint32_t c = GPIOA->CFGLR;

    GPIOA->BSHR = (1U << PIN_SWCLK_BIT) | (1U << PIN_SWDIO_BIT);
    c &= ~(0xFu << PA5_NIB_SHIFT) & ~(0xFu << PA7_NIB_SHIFT);
    c |= ((uint32_t)GPIO_MODE_OUT_PP << PA5_NIB_SHIFT)
       | ((uint32_t)GPIO_MODE_OUT_PP << PA7_NIB_SHIFT);
    GPIOA->CFGLR = c;

    swd_cfglr_out = c;
    swd_cfglr_in  = (c & ~(0xFu << PA7_NIB_SHIFT))
                  | ((uint32_t)GPIO_MODE_IN_PU << PA7_NIB_SHIFT);
    swd_dir_drive();
    swd_line_drive_state = 1u;
}

/* ----------------------------------------------------------------------- */
/* C engine: exact ARM reference frame                                     */
/* ----------------------------------------------------------------------- */

static inline void swd_delay_half(uint32_t d)
{
    if (d != 0u) {
        do {
            __NOP();
        } while (--d != 0u);
    }
}

static inline void swd_clk_pulse(uint32_t d)
{
    GPIOA->BCR  = (1U << PIN_SWCLK_BIT);
    swd_delay_half(d);
    GPIOA->BSHR = (1U << PIN_SWCLK_BIT);
    swd_delay_half(d);
}

static inline void swd_write_bit(uint32_t bit, uint32_t d)
{
    if (bit & 1u) {
        GPIOA->BSHR = (1U << PIN_SWDIO_BIT);
    } else {
        GPIOA->BCR = (1U << PIN_SWDIO_BIT);
    }
    GPIOA->BCR  = (1U << PIN_SWCLK_BIT);
    swd_delay_half(d);
    GPIOA->BSHR = (1U << PIN_SWCLK_BIT);
    swd_delay_half(d);
}

static inline uint32_t swd_read_bit(uint32_t d)
{
    uint32_t bit;

    GPIOA->BCR = (1U << PIN_SWCLK_BIT);
    swd_delay_half(d);
    bit = (GPIOA->INDR >> PIN_SWDIO_SENSE_BIT) & 1u;
    GPIOA->BSHR = (1U << PIN_SWCLK_BIT);
    swd_delay_half(d);
    return bit;
}

/**
 * @brief 一帧完整的 SWD 传输，时钟与延迟完全由参数控制。
 * @param request     SWD 请求字（bit0 APnDP | bit1 RnW | bit3:2 A[3:2]）。
 * @param data        读时接收、写时提供；可为 NULL。
 * @param turn        turnaround 周期数（1..255）。
 * @param idle        idle 周期数。
 * @param data_phase  WAIT/FAULT 时是否补数据相时钟。
 * @param d           半周期延时。
 * @return ACK（或 DAP_TRANSFER_ERROR）。
 */
static uint8_t swd_slow_transfer(uint32_t request, uint32_t *data,
                                 uint32_t turn, uint32_t idle,
                                 uint32_t data_phase, uint32_t d)
{
    uint32_t ack, bit, val, parity, n, i;

    if (turn == 0u) {
        turn = 1u;
    }

    swd_ensure_drive();
    GPIOA->BSHR = (1U << PIN_SWCLK_BIT);

    /* ---- request ---- */
    parity = 0u;
    swd_write_bit(1u, d);
    for (i = 0u; i < 4u; i++) {
        bit = (request >> i) & 1u;
        swd_write_bit(bit, d);
        parity += bit;
    }
    swd_write_bit(parity & 1u, d);
    swd_write_bit(0u, d);
    swd_write_bit(1u, d);

    /* ---- turnaround + ACK ---- */
    swd_line_release();
    for (n = turn; n; n--) {
        swd_clk_pulse(d);
    }

    ack  = swd_read_bit(d);
    ack |= swd_read_bit(d) << 1;
    ack |= swd_read_bit(d) << 2;

    if (ack == DAP_TRANSFER_OK) {
        if ((request & DAP_TRANSFER_RnW) != 0u) {
            if (swd_asm_data != 0u) {
                if (SWD_ReadData32_ASM(&val, d) != 0u) {
                    ack = DAP_TRANSFER_ERROR;
                }
            } else {
                val = 0u;
                parity = 0u;
                for (n = 32u; n; n--) {
                    bit = swd_read_bit(d);
                    parity += bit;
                    val >>= 1;
                    val |= bit << 31;
                }
                bit = swd_read_bit(d);
                if (((parity ^ bit) & 1u) != 0u) {
                    ack = DAP_TRANSFER_ERROR;
                }
            }
            if (data != NULL) {
                *data = val;
            }
            for (n = turn; n; n--) {
                swd_clk_pulse(d);
            }
            swd_line_drive();
        } else {
            for (n = turn; n; n--) {
                swd_clk_pulse(d);
            }
            swd_line_drive();
            val = (data != NULL) ? *data : 0u;
            if (swd_asm_data != 0u) {
                SWD_WriteData32_ASM(val, d);
            } else {
                parity = 0u;
                for (n = 32u; n; n--) {
                    swd_write_bit(val & 1u, d);
                    parity += (val & 1u);
                    val >>= 1;
                }
                swd_write_bit(parity & 1u, d);
            }
        }

        n = idle;
        if (n != 0u) {
            GPIOA->BCR = (1U << PIN_SWDIO_BIT);
            for (; n; n--) {
                swd_clk_pulse(d);
            }
        }
        GPIOA->BSHR = (1U << PIN_SWDIO_BIT);
        return (uint8_t)ack;
    }

    if ((ack == DAP_TRANSFER_WAIT) || (ack == DAP_TRANSFER_FAULT)) {
        if ((data_phase != 0u) && ((request & DAP_TRANSFER_RnW) != 0u)) {
            for (n = 33u; n; n--) {
                swd_clk_pulse(d);
            }
        }
        for (n = turn; n; n--) {
            swd_clk_pulse(d);
        }
        swd_line_drive();
        if ((data_phase != 0u) && ((request & DAP_TRANSFER_RnW) == 0u)) {
            GPIOA->BCR = (1U << PIN_SWDIO_BIT);
            for (n = 33u; n; n--) {
                swd_clk_pulse(d);
            }
        }
        GPIOA->BSHR = (1U << PIN_SWDIO_BIT);
        return (uint8_t)ack;
    }

    for (n = turn + 33u; n; n--) {
        swd_clk_pulse(d);
    }
    swd_line_drive();
    GPIOA->BSHR = (1U << PIN_SWDIO_BIT);
    return (uint8_t)ack;
}

/* ----------------------------------------------------------------------- */
/* Header byte                                                             */
/* ----------------------------------------------------------------------- */

static inline uint8_t swd_make_header(uint32_t request)
{
    uint32_t nib = request & 0x0Fu;

    if (nib != swd_header_nib) {
        uint32_t par = (nib ^ (nib >> 1) ^ (nib >> 2) ^ (nib >> 3)) & 1u;

        swd_header_byte = (uint8_t)(0x81u | (nib << 1) | (par << 5));
        swd_header_nib  = nib;
    }
    return swd_header_byte;
}

/* ----------------------------------------------------------------------- */
/* Public SWD transfer                                                     */
/* ----------------------------------------------------------------------- */

uint8_t SWD_Transfer(uint32_t request, uint32_t *data)
{
    if ((swd_fast_enabled != 0u) &&
        (DAP_Data.swd_conf.turnaround == 1u) &&
        (DAP_Data.swd_conf.data_phase == 0u)) {
        uint8_t header = swd_make_header(request);

        swd_ensure_drive();
        if ((request & DAP_TRANSFER_RnW) != 0u) {
            uint32_t v = 0u;
            uint8_t ack = SWD_Read_GPIO_ASM(header, &v, swd_cfglr_out,
                                            swd_cfglr_in, swd_fast_d);
            if ((ack == DAP_TRANSFER_OK) && (data != NULL)) {
                *data = v;
            }
            if ((ack == DAP_TRANSFER_OK) || (ack == DAP_TRANSFER_ERROR)) {
                swd_idle_run(DAP_Data.transfer.idle_cycles, 0u);
            }
            swd_line_drive_state = 1u;
            return ack;
        }

        {
            uint8_t ack = SWD_Write_GPIO_ASM(header,
                                             (data != NULL) ? *data : 0u,
                                             swd_cfglr_out, swd_cfglr_in,
                                             swd_fast_d);
            if (ack == DAP_TRANSFER_OK) {
                swd_idle_run(DAP_Data.transfer.idle_cycles, 0u);
            }
            swd_line_drive_state = 1u;
            return ack;
        }
    }

    return swd_slow_transfer(request, data,
                             DAP_Data.swd_conf.turnaround,
                             DAP_Data.transfer.idle_cycles,
                             DAP_Data.swd_conf.data_phase,
                             swd_gpio_d);
}

/* Block forms keep the header and line state across words.  They only cover
 * the default SWD frame; anything unusual falls back to SWD_Transfer. */
uint8_t SWD_BlockFastSupported(void)
{
    return (uint8_t)((swd_fast_enabled != 0u) &&
                     (DAP_Data.swd_conf.turnaround == 1u) &&
                     (DAP_Data.swd_conf.data_phase == 0u) &&
                     (DAP_Data.transfer.idle_cycles == 0u));
}

uint8_t SWD_TransferBlockRead(uint32_t request, uint8_t *out,
                              uint32_t count, uint32_t *done)
{
    uint32_t i = 0u;
    uint8_t ack = DAP_TRANSFER_OK;
    uint8_t header;

    if (SWD_BlockFastSupported() == 0u) {
        *done = 0u;
        return DAP_TRANSFER_ERROR;
    }

    header = swd_make_header(request);
    if ((swd_fast_d == 0u) && (count != 0u)) {
        uint32_t n = 0u;
        ack = SWD_ReadBlock_GPIO_ASM(header, out, swd_cfglr_out,
                                     swd_cfglr_in, swd_fast_d, count, &n);
        out += n * 4u;
        i = n;
        if (ack == DAP_TRANSFER_OK) {
            *done = i;
            return ack;
        }
        if ((ack != DAP_TRANSFER_WAIT) && (ack != DAP_TRANSFER_FAULT)) {
            *done = i;
            return ack;
        }
    }
    swd_ensure_drive();
    while (i < count) {
        uint32_t v = 0u;
        uint32_t retry = DAP_Data.transfer.retry_count;

        do {
            ack = SWD_Read_GPIO_ASM(header, &v, swd_cfglr_out,
                                    swd_cfglr_in, swd_fast_d);
        } while ((ack == DAP_TRANSFER_WAIT) && retry-- && !DAP_TransferAbort);
        if (ack != DAP_TRANSFER_OK) {
            break;
        }

        out[0] = (uint8_t)v;
        out[1] = (uint8_t)(v >> 8);
        out[2] = (uint8_t)(v >> 16);
        out[3] = (uint8_t)(v >> 24);
        out += 4;
        i++;
    }

    *done = i;
    return ack;
}

uint8_t SWD_TransferBlockWrite(uint32_t request, const uint8_t *in,
                               uint32_t count, uint32_t *done)
{
    uint32_t i = 0u;
    uint8_t ack = DAP_TRANSFER_OK;
    uint8_t header;

    if (SWD_BlockFastSupported() == 0u) {
        *done = 0u;
        return DAP_TRANSFER_ERROR;
    }

    header = swd_make_header(request);
    if ((swd_fast_d == 0u) && (count != 0u)) {
        uint32_t n = 0u;
        ack = SWD_WriteBlock_GPIO_ASM(header, in, swd_cfglr_out,
                                      swd_cfglr_in, swd_fast_d, count, &n);
        in += n * 4u;
        i = n;
        if (ack == DAP_TRANSFER_OK) {
            *done = i;
            return ack;
        }
        if ((ack != DAP_TRANSFER_WAIT) && (ack != DAP_TRANSFER_FAULT)) {
            *done = i;
            return ack;
        }
    }
    swd_ensure_drive();
    while (i < count) {
        uint32_t v = (uint32_t)in[0] |
                     ((uint32_t)in[1] << 8) |
                     ((uint32_t)in[2] << 16) |
                     ((uint32_t)in[3] << 24);
        uint32_t retry = DAP_Data.transfer.retry_count;

        do {
            ack = SWD_Write_GPIO_ASM(header, v, swd_cfglr_out,
                                     swd_cfglr_in, swd_fast_d);
        } while ((ack == DAP_TRANSFER_WAIT) && retry-- && !DAP_TransferAbort);
        if (ack != DAP_TRANSFER_OK) {
            break;
        }

        in += 4;
        i++;
    }

    *done = i;
    return ack;
}

/* ----------------------------------------------------------------------- */
/* SWJ / SWD sequences                                                     */
/* ----------------------------------------------------------------------- */

void SWJ_Sequence(uint32_t count, const uint8_t *data)
{
    uint32_t val = 0u;
    uint32_t n = 0u;
    uint32_t d = swd_gpio_d;

    swd_ensure_drive();
    while (count--) {
        if (n == 0u) {
            val = *data++;
            n = 8u;
        }
        swd_write_bit(val & 1u, d);
        val >>= 1;
        n--;
    }
}

void SWD_Sequence(uint32_t info, const uint8_t *swdo, uint8_t *swdi)
{
    uint32_t val, bit, n, k;
    uint32_t d = swd_gpio_d;

    n = info & SWD_SEQUENCE_CLK;
    if (n == 0u) {
        n = 64u;
    }

    if ((info & SWD_SEQUENCE_DIN) != 0u) {
        swd_line_release();
        while (n) {
            val = 0u;
            for (k = 8u; k && n; k--, n--) {
                bit = swd_read_bit(d);
                val >>= 1;
                val |= bit << 7;
            }
            val >>= k;
            *swdi++ = (uint8_t)val;
        }
    } else {
        swd_ensure_drive();
        while (n) {
            val = *swdo++;
            for (k = 8u; k && n; k--, n--) {
                swd_write_bit(val & 1u, d);
                val >>= 1;
            }
        }
    }
}

/* ----------------------------------------------------------------------- */
/* Clock selection                                                         */
/* ----------------------------------------------------------------------- */

void Set_Clock_Delay(uint32_t clock)
{
    uint32_t cycles, d;

    if (clock == 0u) {
        clock = DAP_DEFAULT_SWJ_CLOCK;
    }

    swd_fast_enabled = (clock >= SWD_FAST_MIN_CLOCK) ? 1u : 0u;

    cycles = CPU_CLOCK / (2u * clock);
    if (cycles > SWD_GPIO_FIXED) {
        d = (cycles - SWD_GPIO_FIXED + SWD_GPIO_LOOP - 1u) / SWD_GPIO_LOOP;
    } else {
        d = 0u;
    }
    swd_gpio_d = d;

    {
        uint32_t fast_clock = clock;

        if (fast_clock > SWD_FAST_MAX_CLOCK) {
            fast_clock = SWD_FAST_MAX_CLOCK;
        }
        cycles = CPU_CLOCK / (2u * fast_clock);
        if (cycles > SWD_FAST_FIXED) {
            swd_fast_d = (cycles - SWD_FAST_FIXED + SWD_FAST_LOOP - 1u)
                       / SWD_FAST_LOOP;
        } else {
            swd_fast_d = 0u;
        }
    }

    DAP_Data.fast_clock  = swd_fast_enabled;
    DAP_Data.clock_delay = (uint16_t)((d != 0u) ? d : 1u);
}

/* ----------------------------------------------------------------------- */
/* Port setup                                                              */
/* ----------------------------------------------------------------------- */

void PORT_SWD_SETUP(void)
{
    uint32_t c;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB,
                           ENABLE);

    /* PA4 TDO input, PA5 SWCLK output, PA6 SWDI input pull-up, PA7 SWDO output. */
    c = GPIOA->CFGLR;
    c &= ~(0xFu << PA4_NIB_SHIFT)
       & ~(0xFu << PA5_NIB_SHIFT)
       & ~(0xFu << PA6_NIB_SHIFT)
       & ~(0xFu << PA7_NIB_SHIFT);
    c |= ((uint32_t)GPIO_MODE_IN_FLOAT << PA4_NIB_SHIFT)
       | ((uint32_t)GPIO_MODE_OUT_PP   << PA5_NIB_SHIFT)
       | ((uint32_t)GPIO_MODE_IN_PU    << PA6_NIB_SHIFT)
       | ((uint32_t)GPIO_MODE_OUT_PP   << PA7_NIB_SHIFT);
    GPIOA->CFGLR = c;

    swd_cfglr_out = c;
    swd_cfglr_in  = (c & ~(0xFu << PA7_NIB_SHIFT))
                  | ((uint32_t)GPIO_MODE_IN_PU << PA7_NIB_SHIFT);

    /* Idle levels: SWCLK high, SWDIO high, PA6 pull-up. */
    GPIOA->BSHR = (1U << PIN_SWCLK_BIT) | (1U << PIN_SWDIO_BIT)
                | (1U << PIN_SWDIO_SENSE_BIT);

    /* PB10 (CFGHR) = 1T45 direction, push-pull 50 MHz. */
    GPIOB->CFGHR = (GPIOB->CFGHR & ~(0xFu << SWDIR_CFG_SHIFT))
                 | ((uint32_t)GPIO_MODE_OUT_PP << SWDIR_CFG_SHIFT);

    swd_line_drive_state = 0xFFu;
    swd_dir_drive();
    swd_line_drive_state = 1u;
    swd_header_nib = 0xFFFFFFFFu;
}

void PORT_JTAG_SETUP(void)
{
    uint32_t c;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_GPIOC, ENABLE);

    /* PA4 TDO input pull-up, PA5 TCK output, PA7 TMS output. */
    c = GPIOA->CFGLR;
    c &= ~(0xFu << PA4_NIB_SHIFT)
       & ~(0xFu << PA5_NIB_SHIFT)
       & ~(0xFu << PA7_NIB_SHIFT);
    c |= ((uint32_t)GPIO_MODE_IN_PU    << PA4_NIB_SHIFT)
       | ((uint32_t)GPIO_MODE_OUT_PP   << PA5_NIB_SHIFT)
       | ((uint32_t)GPIO_MODE_OUT_PP   << PA7_NIB_SHIFT);
    GPIOA->CFGLR = c;
    GPIOA->BSHR = (1U << PIN_TDO_BIT) | (1U << PIN_SWCLK_BIT)
                | (1U << PIN_SWDIO_BIT);

    /* PC3 TDI output, idles high. */
    GPIOC->CFGLR = (GPIOC->CFGLR & ~(0xFu << (PIN_TDI_BIT * 4)))
                 | ((uint32_t)GPIO_MODE_OUT_PP << (PIN_TDI_BIT * 4));
    GPIOC->BSHR = (1U << PIN_TDI_BIT);

    /* PB10 (CFGHR) = 1T45 direction; TMS is always probe -> target.
     * Preload the latch high before enabling the output. */
    GPIOB->BSHR = (1U << PIN_SWDIR_BIT);
    GPIOB->CFGHR = (GPIOB->CFGHR & ~(0xFu << SWDIR_CFG_SHIFT))
                 | ((uint32_t)GPIO_MODE_OUT_PP << SWDIR_CFG_SHIFT);
    swd_dir_drive();
    swd_line_drive_state = 1u;
}

void PORT_OFF(void)
{
    uint32_t c = GPIOA->CFGLR;

    c &= ~(0xFu << PA5_NIB_SHIFT) & ~(0xFu << PA7_NIB_SHIFT);
    c |= ((uint32_t)GPIO_MODE_IN_FLOAT << PA5_NIB_SHIFT)
       | ((uint32_t)GPIO_MODE_IN_FLOAT << PA7_NIB_SHIFT);
    GPIOA->BSHR = (1U << PIN_SWDIO_BIT);
    GPIOA->CFGLR = c;

    swd_dir_release();
    swd_line_drive_state = 0u;
}

/* ----------------------------------------------------------------------- */
/* Target reset                                                            */
/* ----------------------------------------------------------------------- */

#define DP_IDCODE_R_REQ     0x02u
#define DP_ABORT_W_REQ      0x00u
#define DP_CTRL_STAT_W_REQ  0x04u
#define DP_CTRL_STAT_R_REQ  0x06u
#define DP_SELECT_W_REQ     0x08u

#define AP_CSW_REQ          (DAP_TRANSFER_APnDP | (0U << 2))
#define AP_TAR_REQ          (DAP_TRANSFER_APnDP | (1U << 2))
#define AP_DRW_REQ          (DAP_TRANSFER_APnDP | (3U << 2))

#define AP_CSW_32BIT_INC    0x23000052u
#define CORTEX_AIRCR        0xE000ED0Cu
#define AIRCR_SYSRESETREQ   0x05FA0004u
#define DP_CTRL_STAT_PWRUP  0x50000000u
#define DP_ABORT_CLEAR_ERR  0x0000001Eu
#define DP_ABORT_DAPABORT   0x00000001u
#define DP_STAT_ACK_MASK    0xA0000000u
#define DP_STAT_TRN_MASK    0x00000E20u

static uint8_t swd_reset_xfer(uint32_t request, uint32_t *data)
{
    uint32_t d = swd_gpio_d;

    if (d < SWD_RESET_MIN_DELAY) {
        d = SWD_RESET_MIN_DELAY;
    }
    return swd_slow_transfer(request, data,
                             DAP_Data.swd_conf.turnaround, 0u,
                             DAP_Data.swd_conf.data_phase, d);
}

static uint8_t target_swd_xfer(uint32_t request, uint32_t *val)
{
    uint32_t retry = DAP_Data.transfer.retry_count;
    uint8_t ack;

    if (retry < 100u) {
        retry = 100u;
    }
    do {
        ack = swd_reset_xfer(request, val);
    } while ((ack == DAP_TRANSFER_WAIT) && retry--);

    return ack;
}

static uint8_t swd_link_reset(void)
{
    uint8_t ff[8];
    uint8_t sw[2];
    uint8_t zero = 0x00u;
    uint32_t id = 0u;
    uint32_t i;

    for (i = 0u; i < 8u; i++) {
        ff[i] = 0xFFu;
    }

    SWJ_Sequence(51u, ff);
    sw[0] = 0x9Eu;
    sw[1] = 0xE7u;
    SWJ_Sequence(16u, sw);
    SWJ_Sequence(51u, ff);
    SWJ_Sequence(8u, &zero);

    if (target_swd_xfer(DP_IDCODE_R_REQ, &id) != DAP_TRANSFER_OK) {
        return 0u;
    }
    if ((id == 0u) || (id == 0xFFFFFFFFu)) {
        return 0u;
    }
    return 1u;
}

static uint8_t swd_dp_bringup(void)
{
    uint32_t val;
    uint32_t i;

    if (swd_link_reset() == 0u) {
        return 0u;
    }

    val = DP_ABORT_CLEAR_ERR;
    if (target_swd_xfer(DP_ABORT_W_REQ, &val) != DAP_TRANSFER_OK) {
        return 0u;
    }
    val = 0u;
    if (target_swd_xfer(DP_SELECT_W_REQ, &val) != DAP_TRANSFER_OK) {
        return 0u;
    }
    val = DP_CTRL_STAT_PWRUP;
    if (target_swd_xfer(DP_CTRL_STAT_W_REQ, &val) != DAP_TRANSFER_OK) {
        return 0u;
    }
    for (i = 0u; i < 100u; i++) {
        val = 0u;
        if (target_swd_xfer(DP_CTRL_STAT_R_REQ, &val) != DAP_TRANSFER_OK) {
            return 0u;
        }
        if ((val & DP_STAT_ACK_MASK) == DP_STAT_ACK_MASK) {
            break;
        }
    }
    if (i == 100u) {
        return 0u;
    }

    val = DP_CTRL_STAT_PWRUP | DP_STAT_TRN_MASK;
    if (target_swd_xfer(DP_CTRL_STAT_W_REQ, &val) != DAP_TRANSFER_OK) {
        return 0u;
    }
    val = 0u;
    if (target_swd_xfer(DP_SELECT_W_REQ, &val) != DAP_TRANSFER_OK) {
        return 0u;
    }
    return 1u;
}

static uint8_t swd_aircr_sysresetreq(void)
{
    uint32_t val;

    val = AP_CSW_32BIT_INC;
    if (target_swd_xfer(AP_CSW_REQ, &val) != DAP_TRANSFER_OK) {
        return 0u;
    }
    val = CORTEX_AIRCR;
    if (target_swd_xfer(AP_TAR_REQ, &val) != DAP_TRANSFER_OK) {
        return 0u;
    }
    val = AIRCR_SYSRESETREQ;
    (void)swd_reset_xfer(AP_DRW_REQ, &val);
    return 1u;
}

volatile uint8_t swd_nreset_hook_off = 0u;
static uint8_t swd_nreset_asserted = 0u;

static uint8_t target_soft_reset(void)
{
    uint32_t attempt;

    for (attempt = 0u; attempt < 4u; attempt++) {
        if (DAP_Data.debug_port == DAP_PORT_SWD) {
            if (swd_dp_bringup() == 0u) {
                uint32_t abort_req = DP_ABORT_DAPABORT;
                (void)target_swd_xfer(DP_ABORT_W_REQ, &abort_req);
                continue;
            }
            if (swd_aircr_sysresetreq() != 0u) {
                return 1u;
            }
        } else if (DAP_Data.debug_port == DAP_PORT_JTAG) {
#if (DAP_JTAG != 0)
            if (JTAG_ResetTarget() != 0u) {
                return 1u;
            }
#endif
        } else {
            return 0u;
        }
    }
    return 0u;
}

void TargetNResetAssertHook(void)
{
    if (swd_nreset_hook_off != 0u) {
        return;
    }
    if (swd_nreset_asserted != 0u) {
        return;
    }
    swd_nreset_asserted = 1u;

    if (target_soft_reset() == 0u) {
        return;
    }

    Delayms(1);
    if (DAP_Data.debug_port == DAP_PORT_SWD) {
        (void)swd_dp_bringup();
    }
}

void TargetNResetReleaseHook(void)
{
    swd_nreset_asserted = 0u;
}

uint8_t RESET_TARGET(void)
{
    (void)target_soft_reset();

    swd_nreset_hook_off++;
    PIN_nRESET_OUT(0);
    Delayms(10);
    PIN_nRESET_OUT(1);
    swd_nreset_hook_off--;

    return 0u;
}

/* ----------------------------------------------------------------------- */
/* Compatibility with the old SPI engine's hooks                           */
/* ----------------------------------------------------------------------- */

void swd_note_line_action(void)
{
    swd_line_drive_state = 0xFFu;
}

/* Kept for the vendor 0x84/0x85 commands.  The GPIO engine has no SPI tuning
 * knobs; a host that toggles them simply gets 0 back. */
void swd_tune_set(uint8_t flags)
{
    (void)flags;
}

uint8_t swd_tune_get(void)
{
    return 0u;
}

/* GPIO 引擎暂无故障串可报；vendor 0x88 会回空串。 */
const char *swd_diag_string(void)
{
    return 0;
}