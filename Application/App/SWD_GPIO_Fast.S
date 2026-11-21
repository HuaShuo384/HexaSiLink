/*
 * SWD_GPIO_Fast.S -- bit-exact SWD frames entirely from GPIO registers.
 *
 * Board mapping (2026-11 1T45 revision):
 *   PA5  SWCLK       output, push-pull
 *   PA7  SWDO        output, 1T45 A side
 *   PA6  SWDI        input, 1T45 B side (target side)
 *   PB10 SWDIO_DIR   1T45 direction, 1 = probe drives the target line
 *
 * Why this is fast: PA5 and PA7 are on the same port, and CH32V30x BSHR is a
 * 32-bit register whose upper half resets pins and lower half sets them.  One
 * store therefore drives the data bit and drops SWCLK at the same instant,
 * exactly like the akaLinkCompact reference engine.  The only remaining
 * per-bit work is the shift/or that selects BSHR's set or reset mask.
 *
 * These two entry points implement the *default* CMSIS-DAP frame only:
 * turnaround = 1, data_phase = 0.  idle_cycles is appended by the caller.
 * Anything else is handled by the C engine in SW_DP_GPIO.c.
 *
 * s0 carries the half-bit delay.  It is 0 for the highest verified rate and
 * grows for lower requested clocks, so the generated SWCLK stays at or below
 * what the host asked for while the fixed per-bit work stays minimal.
 *
 * The caller (SW_DP_GPIO.c) passes the two precomputed CFGLR images so the
 * PA7 pad can be released for the turnaround without a read-modify-write.
 */

    .option push
    .option norvc

    .equ GPIOA_BASE,       0x40010800
    .equ GPIOB_BASE,       0x40010C00

    .equ CFGLR_OS,         0x00
    .equ INDR_OS,          0x08
    .equ BSHR_OS,          0x10

    /* BSHR masks: low half = set, high half = reset */
    .equ SWCLK_LOW_MASK,   0x00200000      /* reset PA5 */
    .equ SWCLK_HIGH_MASK,  0x00000020      /* set   PA5 */
    .equ SWDO_LOW_MASK,    0x00800000      /* reset PA7 */
    .equ DIR_DRIVE_MASK,   0x00000400      /* set   PB10: probe -> target */
    .equ DIR_RELEASE_MASK, 0x04000000      /* reset PB10: target -> probe */

    .equ SWDI_SHIFT,       6

/* Half-period delay.  s0 = 0 skips the loop entirely. */
.macro DLY
    beqz    s0, 9f
    mv      t5, s0
8:
    addi    t5, t5, -1
    bnez    t5, 8b
9:
.endm

/*
 * 8 request bits, LSB first.
 * a0 is shifted to zero, so it is free to become the ACK accumulator.
 */
.macro SEND_HEADER
.rept 8
    andi    a5, a0, 1
    slli    a5, a5, 4
    srl     a5, t4, a5                  /* bit=1 -> SWDO set, bit=0 -> reset */
    or      a5, a5, t2                  /* clock low while data changes */
    sw      a5, BSHR_OS(t0)
    srli    a0, a0, 1
    DLY
    sw      t3, BSHR_OS(t0)             /* clock high */
    DLY
.endr
.endm

/* End a frame and reclaim the line without returning (block loop). */
.macro END_TURN_FRAME
    sw      t2, BSHR_OS(t0)
    DLY
    sw      t3, BSHR_OS(t0)
    DLY
    START_DRIVE
.endm

/* Top-speed header: s0 is already zero, so the half-bit delay branches are
 * pure overhead. */
.macro SEND_HEADER_FAST
.rept 8
    andi    a5, a0, 1
    slli    a5, a5, 4
    srl     a5, t4, a5
    or      a5, a5, t2
    sw      a5, BSHR_OS(t0)
    srli    a0, a0, 1
    sw      t3, BSHR_OS(t0)
.endr
.endm

/*
 * One turnaround clock: latch high, drop the clock, release the PA7 pad, hand
 * the line to the target, then raise the clock.  a3 = CFGLR image with PA7 as
 * input.
 */
.macro START_TURNAROUND
    srli    a5, t4, 16
    sw      a5, BSHR_OS(t0)             /* latch high -> pull-up */
    sw      t2, BSHR_OS(t0)             /* clock low first */
    sw      a3, CFGLR_OS(t0)            /* then release the pad */
    li      a6, DIR_RELEASE_MASK
    sw      a6, BSHR_OS(t1)
    DLY
    sw      t3, BSHR_OS(t0)
    DLY
.endm

/* One ACK bit.  The sample is taken while SWCLK is low. */
.macro READ_ACK_BIT, shift, mask
    sw      t2, BSHR_OS(t0)
    nop
    nop
    nop
    nop
    nop
    nop
    lw      a5, INDR_OS(t0)
    nop
    nop
    nop
    sw      t3, BSHR_OS(t0)
    DLY
    srli    a5, a5, \shift
    andi    a5, a5, \mask
    or      a0, a0, a5
.endm

/* Write ACK bit: the six sampling NOPs also fold the write-data parity into
 * a7, so the ACK OK path does not pay a separate parity stall. */
.macro READ_ACK_BIT_W, shift, mask, step
    sw      t2, BSHR_OS(t0)
.if \step == 0
    mv      a6, a1
    mv      a7, a6
    srli    t6, a7, 16
    xor     a7, a7, t6
    srli    t6, a7, 8
    xor     a7, a7, t6
.elseif \step == 1
    srli    t6, a7, 4
    xor     a7, a7, t6
    srli    t6, a7, 2
    xor     a7, a7, t6
    nop
    nop
.else
    srli    t6, a7, 1
    xor     a7, a7, t6
    andi    a7, a7, 1
    nop
    nop
    nop
.endif
    lw      a5, INDR_OS(t0)
    nop
    nop
    nop
    sw      t3, BSHR_OS(t0)
    DLY
    srli    a5, a5, \shift
    andi    a5, a5, \mask
    or      a0, a0, a5
.endm

/* Reclaim the line (called with the clock high, after the turnaround). */
.macro START_DRIVE
    srli    a5, t4, 16
    sw      a5, BSHR_OS(t0)             /* latch high before output */
    sw      a2, CFGLR_OS(t0)
    li      a6, DIR_DRIVE_MASK
    sw      a6, BSHR_OS(t1)
    nop
    nop
    nop
    nop
.endm

/* START_DRIVE plus the first write-bit mask, computed during the DIR settle
 * cycles.  Leaves the low-phase BSHR value in a5; t6 still holds the word. */
.macro START_DRIVE_W
    srli    a5, t4, 16
    sw      a5, BSHR_OS(t0)
    sw      a2, CFGLR_OS(t0)
    li      a6, DIR_DRIVE_MASK
    sw      a6, BSHR_OS(t1)
    andi    a5, t6, 1
    slli    a5, a5, 4
    srl     a5, t4, a5
    or      a5, a5, t2
.endm

/* Last turnaround clock + direction switch, then return. */
.macro END_FRAME
    sw      t2, BSHR_OS(t0)             /* trailing turnaround */
    DLY
    sw      t3, BSHR_OS(t0)
    DLY
    START_DRIVE                         /* take the line back while high */
    lw      s0, 0(sp)
    addi    sp, sp, 16
    ret
.endm

/* One pipelined read bit: sample the current bit, then fold the previous
 * bit during the low phase.  prev is the raw sample from the previous
 * iteration; cur receives the new sample. */
.macro PIPE_READ_BIT, prev, cur
    sw      t2, BSHR_OS(t0)
    lw      \cur, INDR_OS(t0)
    slli    \prev, \prev, 25
    and     \prev, \prev, a4
    srli    t6, t6, 1
    sw      t3, BSHR_OS(t0)
    or      t6, t6, \prev
    add     a7, a7, \prev
    nop
    nop
.endm

/* 32 data bits + parity, software-pipelined at the steady-state sampling
 * point: the previous bit is folded while the current bit is low. */
.macro READ_FAST_BODY
    sw      t2, BSHR_OS(t0)
    lw      a5, INDR_OS(t0)
    nop
    nop
    nop
    sw      t3, BSHR_OS(t0)
    nop
    nop
    nop
    nop
.rept 15
    PIPE_READ_BIT a5, a6
    PIPE_READ_BIT a6, a5
.endr
    PIPE_READ_BIT a5, a6              /* data bit 31 */
    PIPE_READ_BIT a6, a5              /* parity bit */
.endm

/* mode 0 = delayed clock, 1 = top speed */
.macro READ_DATA_BLOCK, mode
.if \mode == 0
.rept 32
    sw      t2, BSHR_OS(t0)
    DLY
    lw      a5, INDR_OS(t0)
    nop
    nop
    nop
    sw      t3, BSHR_OS(t0)
    DLY
    srli    a5, a5, SWDI_SHIFT
    andi    a5, a5, 1
    slli    a5, a5, 31
    srli    t6, t6, 1
    or      t6, t6, a5
    add     a7, a7, a5
.endr

    sw      t2, BSHR_OS(t0)
    DLY
    lw      a5, INDR_OS(t0)
    nop
    nop
    nop
    sw      t3, BSHR_OS(t0)
    DLY
.else
    READ_FAST_BODY
.endif
.endm

.macro WRITE_DATA_BLOCK, fast
.rept 32
    andi    a5, t6, 1
    slli    a5, a5, 4
    srl     a5, t4, a5
    or      a5, a5, t2
    sw      a5, BSHR_OS(t0)
    srli    t6, t6, 1
.if \fast == 0
    DLY
.endif
    sw      t3, BSHR_OS(t0)
.if \fast == 0
    DLY
.endif
.endr

    andi    a5, a7, 1
    slli    a5, a5, 4
    srl     a5, t4, a5
    or      a5, a5, t2
    sw      a5, BSHR_OS(t0)
.if \fast == 0
    DLY
.endif
    sw      t3, BSHR_OS(t0)
.if \fast == 0
    DLY
.endif
.endm

/* Fast write block whose first data-bit mask is already in a5. */
.macro WRITE_DATA_BLOCK_FAST_PRE
    sw      a5, BSHR_OS(t0)
    srli    t6, t6, 1
    sw      t3, BSHR_OS(t0)
.rept 31
    andi    a5, t6, 1
    slli    a5, a5, 4
    srl     a5, t4, a5
    or      a5, a5, t2
    sw      a5, BSHR_OS(t0)
    srli    t6, t6, 1
    sw      t3, BSHR_OS(t0)
.endr

    andi    a5, a7, 1
    slli    a5, a5, 4
    srl     a5, t4, a5
    or      a5, a5, t2
    sw      a5, BSHR_OS(t0)
    sw      t3, BSHR_OS(t0)
.endm

/*==============================================================================
 * uint8_t SWD_Read_GPIO_ASM(uint32_t header, uint32_t *data,
 *                           uint32_t cfglr_out, uint32_t cfglr_in,
 *                           uint32_t half_delay)
 *   a0 = header (8 bits, zero extended), a1 = data pointer
 *   a2 = CFGLR with PA7 output, a3 = CFGLR with PA7 input
 *   a4 = half-bit delay
 *   returns the SWD ACK (or DAP_TRANSFER_ERROR on a parity error)
 *============================================================================*/
    .text
    .align  2
    .globl  SWD_Read_GPIO_ASM
    .type   SWD_Read_GPIO_ASM, @function

SWD_Read_GPIO_ASM:
    addi    sp, sp, -16
    sw      s0, 0(sp)
    mv      s0, a4

    li      t0, GPIOA_BASE
    li      t1, GPIOB_BASE
    li      t2, SWCLK_LOW_MASK
    li      t3, SWCLK_HIGH_MASK
    li      t4, SWDO_LOW_MASK
    li      a4, 0x80000000

    beqz    s0, .Lr_hdr_fast
    SEND_HEADER
    j       .Lr_hdr_done
.Lr_hdr_fast:
    SEND_HEADER_FAST
.Lr_hdr_done:
    START_TURNAROUND

    READ_ACK_BIT 6, 1
    READ_ACK_BIT 5, 2
    READ_ACK_BIT 4, 4

    li      a5, 1
    beq     a0, a5, .Lr_ack_ok
    li      a5, 2
    beq     a0, a5, .Lr_ack_wait
    li      a5, 4
    beq     a0, a5, .Lr_ack_wait
    j       .Lr_ack_error

.Lr_ack_ok:
    mv      t6, x0
    mv      a7, x0
    beqz    s0, .Lr_mode_fast
    READ_DATA_BLOCK 0
    j       .Lr_data_done
.Lr_mode_fast:
    READ_DATA_BLOCK 1
.Lr_data_done:
    srli    a5, a5, SWDI_SHIFT
    andi    a5, a5, 1
    srli    a7, a7, 31
    xor     a5, a5, a7
    andi    a5, a5, 1
    beqz    a5, .Lr_parity_ok
    li      a0, 8
.Lr_parity_ok:
    sw      t6, 0(a1)
    j       .Lr_end

.Lr_ack_wait:
    /* data_phase == 0: one trailing turnaround, then idle. */
    j       .Lr_end

.Lr_ack_error:
    /* Protocol error: 33 clocks released, then the final turnaround clock
     * doubles as the direction switch (total 34 clocks). */
.rept 33
    sw      t2, BSHR_OS(t0)
    DLY
    sw      t3, BSHR_OS(t0)
    DLY
.endr

.Lr_end:
    END_FRAME

    .size   SWD_Read_GPIO_ASM, . - SWD_Read_GPIO_ASM

/*==============================================================================
 * uint8_t SWD_Write_GPIO_ASM(uint32_t header, uint32_t data,
 *                            uint32_t cfglr_out, uint32_t cfglr_in,
 *                            uint32_t half_delay)
 *   a0 = header, a1 = data word, a2/a3 = CFGLR images, a4 = half-bit delay
 *   returns the SWD ACK
 *============================================================================*/
    .text
    .align  2
    .globl  SWD_Write_GPIO_ASM
    .type   SWD_Write_GPIO_ASM, @function

SWD_Write_GPIO_ASM:
    addi    sp, sp, -16
    sw      s0, 0(sp)
    mv      s0, a4

    li      t0, GPIOA_BASE
    li      t1, GPIOB_BASE
    li      t2, SWCLK_LOW_MASK
    li      t3, SWCLK_HIGH_MASK
    li      t4, SWDO_LOW_MASK
    li      a4, 0x80000000

    beqz    s0, .Lw_hdr_fast
    SEND_HEADER
    j       .Lw_hdr_done
.Lw_hdr_fast:
    SEND_HEADER_FAST
.Lw_hdr_done:
    START_TURNAROUND

    READ_ACK_BIT_W 6, 1, 0
    READ_ACK_BIT_W 5, 2, 1
    READ_ACK_BIT_W 4, 4, 2

    li      a5, 1
    beq     a0, a5, .Lw_ack_ok
    li      a5, 2
    beq     a0, a5, .Lw_ack_wait
    li      a5, 4
    beq     a0, a5, .Lw_ack_wait
    j       .Lw_ack_error

.Lw_ack_ok:
    /* a7 already holds the parity folded during the ACK sampling waits */
    mv      t6, a1

    /* trailing turnaround (one clock), line still released */
    sw      t2, BSHR_OS(t0)
    DLY
    sw      t3, BSHR_OS(t0)
    DLY

    /* Take the line back while the clock is high, then send 32 data bits
     * LSB first.  The first fast-path bit is precomputed in START_DRIVE_W. */
    beqz    s0, .Lw_data_fast
    START_DRIVE
    WRITE_DATA_BLOCK 0
    j       .Lw_data_done
.Lw_data_fast:
    START_DRIVE_W
    WRITE_DATA_BLOCK_FAST_PRE
.Lw_data_done:
    srli    a5, t4, 16
    sw      a5, BSHR_OS(t0)             /* leave SWDIO driven high */
    lw      s0, 0(sp)
    addi    sp, sp, 16
    ret

.Lw_ack_wait:
    /* data_phase == 0: one trailing turnaround, then idle. */
    j       .Lw_end

.Lw_ack_error:
.rept 33
    sw      t2, BSHR_OS(t0)
    DLY
    sw      t3, BSHR_OS(t0)
    DLY
.endr

.Lw_end:
    END_FRAME

    .size   SWD_Write_GPIO_ASM, . - SWD_Write_GPIO_ASM

    .option pop
/*==============================================================================
 * Data-phase-only helpers used by the C frame at lower clocks and for unusual
 * configurations.  The caller has already sent the request and sampled ACK OK,
 * and has left SWCLK high.  These functions do not touch direction or CFGLR.
 *============================================================================*/

/* uint32_t SWD_ReadData32_ASM(uint32_t *data, uint32_t half_delay)
 *   returns 1 on a parity error, 0 on success */
    .text
    .align  2
    .globl  SWD_ReadData32_ASM
    .type   SWD_ReadData32_ASM, @function
SWD_ReadData32_ASM:
    addi    sp, sp, -16
    sw      s0, 0(sp)
    mv      s0, a1

    li      t0, GPIOA_BASE
    li      t2, SWCLK_LOW_MASK
    li      t3, SWCLK_HIGH_MASK
    li      a4, 0x80000000
    mv      t6, x0
    mv      a7, x0

.rept 32
    sw      t2, BSHR_OS(t0)
    DLY
    lw      a5, INDR_OS(t0)
    nop
    nop
    nop
    sw      t3, BSHR_OS(t0)
    DLY
    srli    a5, a5, SWDI_SHIFT
    andi    a5, a5, 1
    slli    a5, a5, 31
    srli    t6, t6, 1
    or      t6, t6, a5
    add     a7, a7, a5
.endr

    /* parity bit */
    sw      t2, BSHR_OS(t0)
    DLY
    lw      a5, INDR_OS(t0)
    nop
    nop
    nop
    sw      t3, BSHR_OS(t0)
    DLY

    sw      t6, 0(a0)
    srli    a5, a5, SWDI_SHIFT
    andi    a5, a5, 1
    srli    a7, a7, 31
    xor     a5, a5, a7
    andi    a0, a5, 1
    lw      s0, 0(sp)
    addi    sp, sp, 16
    ret
    .size   SWD_ReadData32_ASM, . - SWD_ReadData32_ASM

/* void SWD_WriteData32_ASM(uint32_t data, uint32_t half_delay) */
    .text
    .align  2
    .globl  SWD_WriteData32_ASM
    .type   SWD_WriteData32_ASM, @function
SWD_WriteData32_ASM:
    addi    sp, sp, -16
    sw      s0, 0(sp)
    mv      s0, a1

    li      t0, GPIOA_BASE
    li      t2, SWCLK_LOW_MASK
    li      t3, SWCLK_HIGH_MASK
    li      t4, SWDO_LOW_MASK
    mv      t6, a0

    /* parity of the data word, folded into one bit */
    mv      a7, t6
    srli    a5, a7, 16
    xor     a7, a7, a5
    srli    a5, a7, 8
    xor     a7, a7, a5
    srli    a5, a7, 4
    xor     a7, a7, a5
    srli    a5, a7, 2
    xor     a7, a7, a5
    srli    a5, a7, 1
    xor     a7, a7, a5
    andi    a7, a7, 1

.rept 32
    andi    a5, t6, 1
    slli    a5, a5, 4
    srl     a5, t4, a5
    or      a5, a5, t2
    sw      a5, BSHR_OS(t0)
    srli    t6, t6, 1
    DLY
    sw      t3, BSHR_OS(t0)
    DLY
.endr

    andi    a5, a7, 1
    slli    a5, a5, 4
    srl     a5, t4, a5
    or      a5, a5, t2
    sw      a5, BSHR_OS(t0)
    DLY
    sw      t3, BSHR_OS(t0)
    DLY

    lw      s0, 0(sp)
    addi    sp, sp, 16
    ret
    .size   SWD_WriteData32_ASM, . - SWD_WriteData32_ASM

/*==============================================================================
 * Top-speed block helpers.  One call runs the whole block, so the GPIO
 * constants, header, CFGLR images and line state are set up once per block
 * instead of once per word.
 *============================================================================*/
    .option push
    .option norvc

/* uint8_t SWD_ReadBlock_GPIO_ASM(uint32_t header, uint8_t *out,
 *                               uint32_t cfglr_out, uint32_t cfglr_in,
 *                               uint32_t half_delay, uint32_t count,
 *                               uint32_t *done)
 *   a0=header, a1=out, a2/a3=CFGLR, a4=delay, a5=count, a6=done pointer
 */
    .text
    .align  2
    .globl  SWD_ReadBlock_GPIO_ASM
    .type   SWD_ReadBlock_GPIO_ASM, @function

SWD_ReadBlock_GPIO_ASM:
    addi    sp, sp, -32
    sw      s0, 0(sp)
    sw      s1, 4(sp)
    sw      s2, 8(sp)
    sw      s3, 12(sp)
    sw      s4, 16(sp)
    sw      s5, 20(sp)
    mv      s0, a4
    mv      s1, a1
    mv      s2, a5
    mv      s3, a0
    mv      s4, a6
    li      s5, 0

    li      t0, GPIOA_BASE
    li      t1, GPIOB_BASE
    li      t2, SWCLK_LOW_MASK
    li      t3, SWCLK_HIGH_MASK
    li      t4, SWDO_LOW_MASK
    li      a4, 0x80000000
    beqz    s2, .Lrb_ok_end

.Lrb_loop:
    mv      a0, s3
    SEND_HEADER_FAST
    START_TURNAROUND

    READ_ACK_BIT 6, 1
    READ_ACK_BIT 5, 2
    READ_ACK_BIT 4, 4

    li      a5, 1
    beq     a0, a5, .Lrb_ack_ok
    li      a5, 2
    beq     a0, a5, .Lrb_ack_wait
    li      a5, 4
    beq     a0, a5, .Lrb_ack_wait
    j       .Lrb_ack_error

.Lrb_ack_ok:
    mv      t6, x0
    mv      a7, x0
    READ_FAST_BODY

    srli    a5, a5, SWDI_SHIFT
    andi    a5, a5, 1
    srli    a7, a7, 31
    xor     a5, a5, a7
    andi    a5, a5, 1
    bnez    a5, .Lrb_parity_err

    sb      t6, 0(s1)
    srli    a5, t6, 8
    sb      a5, 1(s1)
    srli    a5, t6, 16
    sb      a5, 2(s1)
    srli    a5, t6, 24
    sb      a5, 3(s1)
    addi    s1, s1, 4
    addi    s5, s5, 1

    END_TURN_FRAME
    addi    s2, s2, -1
    bnez    s2, .Lrb_loop
    j       .Lrb_ok_end

.Lrb_parity_err:
    li      a0, 8
    END_TURN_FRAME
    j       .Lrb_finish

.Lrb_ack_wait:
    END_TURN_FRAME
    j       .Lrb_finish

.Lrb_ack_error:
.rept 33
    sw      t2, BSHR_OS(t0)
    DLY
    sw      t3, BSHR_OS(t0)
    DLY
.endr
    END_TURN_FRAME
    j       .Lrb_finish

.Lrb_ok_end:
    li      a0, 1

.Lrb_finish:
    sw      s5, 0(s4)
    lw      s0, 0(sp)
    lw      s1, 4(sp)
    lw      s2, 8(sp)
    lw      s3, 12(sp)
    lw      s4, 16(sp)
    lw      s5, 20(sp)
    addi    sp, sp, 32
    ret
    .size   SWD_ReadBlock_GPIO_ASM, . - SWD_ReadBlock_GPIO_ASM

/* uint8_t SWD_WriteBlock_GPIO_ASM(uint32_t header, const uint8_t *in,
 *                                uint32_t cfglr_out, uint32_t cfglr_in,
 *                                uint32_t half_delay, uint32_t count,
 *                                uint32_t *done)
 */
    .text
    .align  2
    .globl  SWD_WriteBlock_GPIO_ASM
    .type   SWD_WriteBlock_GPIO_ASM, @function

SWD_WriteBlock_GPIO_ASM:
    addi    sp, sp, -32
    sw      s0, 0(sp)
    sw      s1, 4(sp)
    sw      s2, 8(sp)
    sw      s3, 12(sp)
    sw      s4, 16(sp)
    sw      s5, 20(sp)
    mv      s0, a4
    mv      s1, a1
    mv      s2, a5
    mv      s3, a0
    mv      s4, a6
    li      s5, 0

    li      t0, GPIOA_BASE
    li      t1, GPIOB_BASE
    li      t2, SWCLK_LOW_MASK
    li      t3, SWCLK_HIGH_MASK
    li      t4, SWDO_LOW_MASK
    li      a4, 0x80000000
    beqz    s2, .Lwb_ok_end

.Lwb_loop:
    lbu     t6, 0(s1)
    lbu     a5, 1(s1)
    slli    a5, a5, 8
    or      t6, t6, a5
    lbu     a5, 2(s1)
    slli    a5, a5, 16
    or      t6, t6, a5
    lbu     a5, 3(s1)
    slli    a5, a5, 24
    or      t6, t6, a5

    mv      a1, t6
    mv      a0, s3
    SEND_HEADER_FAST
    START_TURNAROUND

    READ_ACK_BIT_W 6, 1, 0
    READ_ACK_BIT_W 5, 2, 1
    READ_ACK_BIT_W 4, 4, 2

    li      a5, 1
    beq     a0, a5, .Lwb_ack_ok
    li      a5, 2
    beq     a0, a5, .Lwb_ack_wait
    li      a5, 4
    beq     a0, a5, .Lwb_ack_wait
    j       .Lwb_ack_error

.Lwb_ack_ok:
    mv      t6, a1
    sw      t2, BSHR_OS(t0)
    DLY
    sw      t3, BSHR_OS(t0)
    DLY
    START_DRIVE_W
    WRITE_DATA_BLOCK_FAST_PRE

    srli    a5, t4, 16
    sw      a5, BSHR_OS(t0)             /* leave SWDIO driven high */
    addi    s1, s1, 4
    addi    s5, s5, 1
    addi    s2, s2, -1
    bnez    s2, .Lwb_loop
    j       .Lwb_ok_end

.Lwb_ack_wait:
    END_TURN_FRAME
    j       .Lwb_finish

.Lwb_ack_error:
.rept 33
    sw      t2, BSHR_OS(t0)
    DLY
    sw      t3, BSHR_OS(t0)
    DLY
.endr
    END_TURN_FRAME
    j       .Lwb_finish

.Lwb_ok_end:
    li      a0, 1

.Lwb_finish:
    sw      s5, 0(s4)
    lw      s0, 0(sp)
    lw      s1, 4(sp)
    lw      s2, 8(sp)
    lw      s3, 12(sp)
    lw      s4, 16(sp)
    lw      s5, 20(sp)
    addi    sp, sp, 32
    ret
    .size   SWD_WriteBlock_GPIO_ASM, . - SWD_WriteBlock_GPIO_ASM

    .option pop
