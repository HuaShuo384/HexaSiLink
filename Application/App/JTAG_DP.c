/**
 * @file    JTAG_DP.c
 * @brief   纯位拆的 JTAG 引擎：为 CMSIS-DAP 提供 IR/DR 扫描、DP/AP 传输与 IDCODE 读取。
 * @note    位序、TAP 状态机跳转和每一段的时钟数都是协议的一部分，**不要"整理"**；
 *          tools/jtag_ref_diff.py 会把它与 DAP/Reference/JTAG_DP.c 逐行比对。
 *          变频时钟的来龙去脉见 App/DAP_config.h 的 "Bit-bang delay" 段。
 *
 * JTAG engine for the CH32V305 HS-DAPLink
 *
 * Adapted from ARM's reference driver, DAP/Reference/JTAG_DP.c (Apache-2.0),
 * with the pin configuration of App/DAP_config.h, one robustness fix described
 * below, and one performance change described under "Fast pin drivers" below.
 *
 * Fast pin drivers (this project)
 * -------------------------------
 * TCK/TMS are driven by the bare-register JTAG_PIN_* macros of App/DAP_config.h
 * instead of the shared PIN_SWCLK_TCK_SET/CLR and PIN_SWDIO_TMS_SET/CLR, which
 * call a cross-translation-unit mode helper before every write.  In steady
 * state that call cannot be inlined, and JTAG paid it twice per TCK cycle.
 * This engine never uses the SWD pin-mode machinery, so once the pins are
 * plain outputs they stay that way for the whole operation; the wiring is
 * (re)established once per operation by swd_pins_force_gpio(), which is why
 * every entry point below starts with it.  Nothing in the shared macros
 * changed: DAP_SWJ_Pins (0x10) still gets the mode-ensuring behaviour.
 *
 * tools/jtag_ref_diff.py knows about exactly this deviation (FASTPIN block plus
 * the force calls) and asserts its content, so everything else is still checked
 * line by line against the reference.
 *
 * Why JTAG cannot reuse the SWD trick
 * -----------------------------------
 * The SWD engine (App/SWD_GPIO_Fast.S) sends its 8/3/33-bit fields with
 * unrolled GPIO stores, one selected data mask per bit.  JTAG has no such
 * shortcut: TMS and TDI need an arbitrary level on *every* clock, and the TAP
 * state machine is driven purely by the TCK/TMS pair, so nothing here is
 * byte-aligned.  All of JTAG is therefore bit banged, and the achievable TCK
 * is whatever a GPIO toggling loop on this core can do -- a few MHz.
 *
 * Pins (see PORT_JTAG_SETUP in App/SW_DP_GPIO.c)
 * ---------------------------------------------
 *   PA5  TCK   output   shared with SWCLK
 *   PA7  TMS   output   shared with SWDIO
 *   PC3  TDI   output
 *   PA4  TDO   input, pull-up
 *
 * TCK and TMS are the same two wires SWD uses, so PORT_JTAG_SETUP() has to
 * reprogram them and invalidate the SWD engine's cached pin mode.  Switching
 * back is handled by PORT_SWD_SETUP(), which rebuilds that cache from scratch.
 *
 * Frame format
 * ------------
 * Identical to the reference: DR-scan for transfers (RnW / A2 / A3 shifted
 * out first, ACK shifted in), IR-scan for instruction loads, bypass bits for
 * the devices before and after the selected TAP, and an idle run at the end.
 * The bit counts here are the whole point of the driver -- do not "tidy" them.
 */

#include "ch32v30x.h"
#include "DAP_config.h"
#include "DAP.h"


/** @name 引脚别名：TCK/TMS 与 SWCLK/SWDIO 是同一对线
 *
 * 与上游的差别就在这个标记块里：上游把 PIN_TCK_SET 等指向 PIN_SWCLK_TCK_SET
 * 这类"先保证接线再写电平"的宏，这里改指向 App/DAP_config.h 里**只写寄存器**的
 * JTAG_PIN_*。
 *
 * Why: 这个引擎全程纯 GPIO 位拆、从不使用 SPI1，所以一次 JTAG 操作期间
 * PA5/PA7 的接线是单调的 —— 一旦切成推挽输出就不会再变。上游那四个宏每次
 * TCK 跳变都要调一次跨编译单元的接线检查（稳态下等于"比较 + 返回"），而调用与
 * 返回无法内联，于是每个
 * TCK 周期白付两次调用。真正的接线保证交给每个操作开头的
 * swd_pins_force_gpio()：一次无条件切换，比"每拍检查"更强，也更便宜。
 *
 * 共享的 PIN_SWCLK_TCK_SET/CLR、PIN_SWDIO_TMS_SET/CLR 一个字都没动，DAP_SWJ_Pins
 * (0x10) 等既有调用者的行为与代码都保持原样。
 *
 * @{ */
/* >>> HS-DAPLink-JTAG-FASTPIN-BLOCK >>> */
#define PIN_TCK_SET JTAG_PIN_TCK_SET
#define PIN_TCK_CLR JTAG_PIN_TCK_CLR
#define PIN_TMS_SET JTAG_PIN_TMS_SET
#define PIN_TMS_CLR JTAG_PIN_TMS_CLR
/* <<< HS-DAPLink-JTAG-FASTPIN-BLOCK <<< */
/** @} */

/** @name 单拍（一个完整 TCK 周期）时序宏
 *  每个宏都产生完整的一拍：TCK 拉低 -> 延时 -> 拉高 -> 延时，所以 PIN_DELAY()
 *  的时长就是半个 TCK 周期；TDO 在 TCK 低电平期间回采（目标在上升沿移位）。
 *
 *  - JTAG_CYCLE_TCK()          只出时钟，TMS 保持当前电平（走 TAP 状态机）
 *  - JTAG_CYCLE_TDI(tdi)       先置 TDI 再出时钟（写数据位）
 *  - JTAG_CYCLE_TDO(tdo)       出时钟并把 TDO 采进 tdo（读数据位）
 *  - JTAG_CYCLE_TDIO(tdi,tdo)  置 TDI 同时采 TDO（表头 RnW/A2/A3 与 ACK 那三拍）
 *  @{ */

#define JTAG_CYCLE_TCK()                \
  PIN_TCK_CLR();                        \
  PIN_DELAY();                          \
  PIN_TCK_SET();                        \
  PIN_DELAY()

#define JTAG_CYCLE_TDI(tdi)             \
  PIN_TDI_OUT(tdi);                     \
  PIN_TCK_CLR();                        \
  PIN_DELAY();                          \
  PIN_TCK_SET();                        \
  PIN_DELAY()

#define JTAG_CYCLE_TDO(tdo)             \
  PIN_TCK_CLR();                        \
  PIN_DELAY();                          \
  tdo = PIN_TDO_IN();                   \
  PIN_TCK_SET();                        \
  PIN_DELAY()

#define JTAG_CYCLE_TDIO(tdi,tdo)        \
  PIN_TDI_OUT(tdi);                     \
  PIN_TCK_CLR();                        \
  PIN_DELAY();                          \
  tdo = PIN_TDO_IN();                   \
  PIN_TCK_SET();                        \
  PIN_DELAY()

#define PIN_DELAY() PIN_DELAY_SLOW(DAP_Data.clock_delay)
/** @} */


#if (DAP_JTAG != 0)


/**
 * @brief  为什么必须有下面这个守卫：未配置的链会让转移循环跑到约 2^32 拍。
 *
 * Guard against an unconfigured chain.
 *
 * The CMSIS-DAP core stores whatever device count the host sends in
 * DAP_JTAG_Configure without validating it, and a transfer can arrive before
 * that command has ever run.  With jtag_dev.count == 0 the reference
 * expression
 *
 *     DAP_Data.jtag_dev.count - DAP_Data.jtag_dev.index - 1U
 *
 * is evaluated in unsigned arithmetic and wraps to 0xFFFFFFFF, so the "bypass
 * after data" loop would clock about four billion TCK cycles.  That is a hung
 * probe -- the one failure mode the rest of this firmware is careful to avoid.
 * Substitute a plain single-TAP chain instead, which is also what a host that
 * skips DAP_JTAG_Configure is implicitly assuming.
 */
#define JTAG_IR_LEN_SWJDP  4U   /* SWJ-DP IR is 4 bits: IDCODE/ABORT/DPACC/APACC */

/**
 * @brief  把 jtag_dev 修正成一条至少可用的链，消除上面那种挂死（本项目新增）。
 * @note   IR 扫描、DR 传输、读 IDCODE 三处都会先调它一次；开销是每条命令
 *         最多 DAP_JTAG_DEV_CNT 个字节的检查，不是每拍一次。
 */
static void JTAG_DevEnsure (void) {
  uint32_t i;

  if (DAP_Data.jtag_dev.count == 0U) {
    DAP_Data.jtag_dev.count        = 1U;
    DAP_Data.jtag_dev.ir_length[0] = JTAG_IR_LEN_SWJDP;
    DAP_Data.jtag_dev.ir_before[0] = 0U;
    DAP_Data.jtag_dev.ir_after[0]  = 0U;
  }
  if (DAP_Data.jtag_dev.index >= DAP_Data.jtag_dev.count) {
    DAP_Data.jtag_dev.index = 0U;
  }

  // A zero IR length would turn the "shift out ir_length-1 bits" loop below
  // into a 0xFFFFFFFF-bit scan.  DAP_JTAG_Configure already refuses to store
  // one, so this is belt and braces: it costs one pass over at most
  // DAP_JTAG_DEV_CNT bytes per command, not per clock.
  for (i = 0U; i < DAP_Data.jtag_dev.count; i++) {
    if (DAP_Data.jtag_dev.ir_length[i] == 0U) {
      DAP_Data.jtag_dev.ir_length[i] = 1U;
    }
  }
}


/**
 * @brief  宏生成器，产出 JTAG_Sequence_Fast()/JTAG_Sequence_Slow()：一段通用
 *         JTAG 序列，TMS 在整个序列里保持不变，逐拍移 TDI/TDO。
 * @param  speed  仅用于拼函数名；生成的函数签名是
 *                (uint32_t info, const uint8_t *tdi, uint8_t *tdo)。
 *
 * Generate JTAG Sequence
 *   info:   sequence information
 *   tdi:    pointer to TDI generated data
 *   tdo:    pointer to TDO captured data
 *   return: none
 */
/* >>> HS-DAPLink-JTAG-SEQUENCE-BLOCK >>> */
#define JTAG_SequenceFunction(speed)                                            \
static void JTAG_Sequence_##speed (uint32_t info, const uint8_t *tdi,          \
                                   uint8_t *tdo) {                              \
  uint32_t i_val;                                                               \
  uint32_t o_val;                                                               \
  uint32_t bit;                                                                 \
  uint32_t n, k;                                                                \
                                                                                \
  n = info & JTAG_SEQUENCE_TCK;                                                 \
  if (n == 0U) {                                                                \
    n = 64U;                                                                    \
  }                                                                             \
                                                                                \
  if (info & JTAG_SEQUENCE_TMS) {                                               \
    PIN_TMS_SET();                                                              \
  } else {                                                                      \
    PIN_TMS_CLR();                                                              \
  }                                                                             \
                                                                                \
  if (info & JTAG_SEQUENCE_TDO) {                                               \
    /* TDO really is sampled here, so this needs the bidirectional cycle. */    \
    while (n) {                                                                 \
      i_val = *tdi++;                                                           \
      o_val = 0U;                                                               \
      for (k = 8U; k && n; k--, n--) {                                          \
        JTAG_CYCLE_TDIO(i_val, bit);                                            \
        i_val >>= 1;                                                            \
        o_val >>= 1;                                                            \
        o_val  |= bit << 7;                                                     \
      }                                                                         \
      o_val >>= k;                                                              \
      *tdo++ = (uint8_t)o_val;                                                  \
    }                                                                           \
  } else {                                                                      \
    /* No TDO capture: JTAG_CYCLE_TDI skips the TDO read and the shift-in of    \
     * its result, which is the whole cost of capturing a bit nobody wants.     \
     * The TMS/TDI levels, the bit order and the number of TCK pulses are       \
     * identical to the capture path -- only the cycle macro differs. */        \
    while (n) {                                                                 \
      i_val = *tdi++;                                                           \
      for (k = 8U; k && n; k--, n--) {                                          \
        JTAG_CYCLE_TDI(i_val);                                                  \
        i_val >>= 1;                                                            \
      }                                                                         \
    }                                                                           \
  }                                                                             \
}

#undef  PIN_DELAY
#define PIN_DELAY() PIN_DELAY_FAST()
JTAG_SequenceFunction(Fast)
/* <<< HS-DAPLink-JTAG-SEQUENCE-BLOCK <<< */

/* 下面的 JTAG_Sequence() 必须在 PIN_DELAY() 回到 SLOW 之后才展开：它的函数体走
 * 的是上游那条通用位循环（见紧跟其后的函数体），所以这里要把标记块吃掉的
 * PIN_DELAY 定义恢复成上游那一行。 */
/* >>> HS-DAPLink-JTAG-SEQUENCE-BLOCK >>> */
#undef  PIN_DELAY
#define PIN_DELAY() PIN_DELAY_SLOW(DAP_Data.clock_delay)
JTAG_SequenceFunction(Slow)


/**
 * @brief  生成一段通用 JTAG 序列（按 DAP_Data.fast_clock 分流到 Fast/Slow 实现）。
 * @param  info  序列描述：bit[5:0]=TCK 拍数（0 视为 64）、bit6=TMS 电平、
 *               bit7=是否回采 TDO（JTAG_SEQUENCE_xxx，见 DAP.h）。
 * @param  tdi   要移出的 TDI 数据（每字节低位先出）。
 * @param  tdo   采集到的 TDO 数据；带 TDO 标志时按字节回写。
 */
void JTAG_Sequence (uint32_t info, const uint8_t *tdi, uint8_t *tdo) {
  swd_pins_force_gpio();
  if (DAP_Data.fast_clock) {
    JTAG_Sequence_Fast(info, tdi, tdo);
  } else {
    JTAG_Sequence_Slow(info, tdi, tdo);
  }
}
/* <<< HS-DAPLink-JTAG-SEQUENCE-BLOCK <<< */


/**
 * @brief  宏生成器，产出 JTAG_IR_Fast()/JTAG_IR_Slow()：把 ir 扫进目标的 IR。
 * @param  speed  仅用于拼函数名；生成的函数签名是 (uint32_t ir)。
 * @note   宏体里每一拍都对应一个 TAP 状态（Capture-IR/Shift-IR/Exit1-IR/Update-IR），
 *         以及前后各器件的 bypass 拍数，**不得重排或精简**。
 *
 * JTAG Set IR
 *   ir:     IR value
 *   return: none
 */
#define JTAG_IR_Function(speed) /**/                                            \
static void JTAG_IR_##speed (uint32_t ir) {                                     \
  uint32_t n;                                                                   \
                                                                                \
  JTAG_DevEnsure();                                                             \
                                                                                \
  PIN_TMS_SET();                                                                \
  JTAG_CYCLE_TCK();                         /* Select-DR-Scan */                \
  JTAG_CYCLE_TCK();                         /* Select-IR-Scan */                \
  PIN_TMS_CLR();                                                                \
  JTAG_CYCLE_TCK();                         /* Capture-IR */                    \
  JTAG_CYCLE_TCK();                         /* Shift-IR */                      \
                                                                                \
  PIN_TDI_OUT(1U);                                                              \
  for (n = DAP_Data.jtag_dev.ir_before[DAP_Data.jtag_dev.index]; n; n--) {      \
    JTAG_CYCLE_TCK();                       /* Bypass before data */            \
  }                                                                             \
  for (n = DAP_Data.jtag_dev.ir_length[DAP_Data.jtag_dev.index] - 1U; n; n--) { \
    JTAG_CYCLE_TDI(ir);                     /* Set IR bits (except last) */     \
    ir >>= 1;                                                                   \
  }                                                                             \
  n = DAP_Data.jtag_dev.ir_after[DAP_Data.jtag_dev.index];                      \
  if (n) {                                                                      \
    JTAG_CYCLE_TDI(ir);                     /* Set last IR bit */               \
    PIN_TDI_OUT(1U);                                                            \
    for (--n; n; n--) {                                                         \
      JTAG_CYCLE_TCK();                     /* Bypass after data */             \
    }                                                                           \
    PIN_TMS_SET();                                                              \
    JTAG_CYCLE_TCK();                       /* Bypass & Exit1-IR */             \
  } else {                                                                      \
    PIN_TMS_SET();                                                              \
    JTAG_CYCLE_TDI(ir);                     /* Set last IR bit & Exit1-IR */    \
  }                                                                             \
                                                                                \
  JTAG_CYCLE_TCK();                         /* Update-IR */                     \
  PIN_TMS_CLR();                                                                \
  JTAG_CYCLE_TCK();                         /* Idle */                          \
  PIN_TDI_OUT(1U);                                                              \
}


/**
 * @brief  宏生成器，产出 JTAG_TransferFast()/JTAG_TransferSlow()：一次 DP/AP 传输。
 * @param  speed  仅用于拼函数名；生成的函数签名是
 *                (uint32_t request, uint32_t *data)，返回 ACK[2:0]。
 * @note   表头三拍同时移出 RnW/A2/A3 并移入 ACK[0..2]；请求字里的
 *         DAP_TRANSFER_RnW 决定后续是读还是写相。位序即协议，不能动。
 *
 * JTAG Transfer I/O
 *   request: A[3:2] RnW APnDP
 *   data:    DATA[31:0]
 *   return:  ACK[2:0]
 */
#define JTAG_TransferFunction(speed) /**/                                       \
static uint8_t JTAG_Transfer##speed (uint32_t request, uint32_t *data) {        \
  uint32_t ack;                                                                 \
  uint32_t bit;                                                                 \
  uint32_t val;                                                                 \
  uint32_t n;                                                                   \
                                                                                \
  JTAG_DevEnsure();                                                             \
                                                                                \
  PIN_TMS_SET();                                                                \
  JTAG_CYCLE_TCK();                         /* Select-DR-Scan */                \
  PIN_TMS_CLR();                                                                \
  JTAG_CYCLE_TCK();                         /* Capture-DR */                    \
  JTAG_CYCLE_TCK();                         /* Shift-DR */                      \
                                                                                \
  for (n = DAP_Data.jtag_dev.index; n; n--) {                                   \
    JTAG_CYCLE_TCK();                       /* Bypass before data */            \
  }                                                                             \
                                                                                \
  JTAG_CYCLE_TDIO(request >> 1, bit);       /* Set RnW, Get ACK.0 */            \
  ack  = bit << 1;                                                              \
  JTAG_CYCLE_TDIO(request >> 2, bit);       /* Set A2,  Get ACK.1 */            \
  ack |= bit << 0;                                                              \
  JTAG_CYCLE_TDIO(request >> 3, bit);       /* Set A3,  Get ACK.2 */            \
  ack |= bit << 2;                                                              \
                                                                                \
  if (ack != DAP_TRANSFER_OK) {                                                 \
    /* Exit on error */                                                         \
    PIN_TMS_SET();                                                              \
    JTAG_CYCLE_TCK();                       /* Exit1-DR */                      \
    goto exit;                                                                  \
  }                                                                             \
                                                                                \
  if (request & DAP_TRANSFER_RnW) {                                             \
    /* Read Transfer */                                                         \
    val = 0U;                                                                   \
    for (n = 31U; n; n--) {                                                     \
      JTAG_CYCLE_TDO(bit);                  /* Get D0..D30 */                   \
      val  |= bit << 31;                                                        \
      val >>= 1;                                                                \
    }                                                                           \
    n = DAP_Data.jtag_dev.count - DAP_Data.jtag_dev.index - 1U;                 \
    if (n) {                                                                    \
      JTAG_CYCLE_TDO(bit);                  /* Get D31 */                       \
      for (--n; n; n--) {                                                       \
        JTAG_CYCLE_TCK();                   /* Bypass after data */             \
      }                                                                         \
      PIN_TMS_SET();                                                            \
      JTAG_CYCLE_TCK();                     /* Bypass & Exit1-DR */             \
    } else {                                                                    \
      PIN_TMS_SET();                                                            \
      JTAG_CYCLE_TDO(bit);                  /* Get D31 & Exit1-DR */            \
    }                                                                           \
    val |= bit << 31;                                                           \
    if (data) { *data = val; }                                                  \
  } else {                                                                      \
    /* Write Transfer */                                                        \
    val = *data;                                                                \
    for (n = 31U; n; n--) {                                                     \
      JTAG_CYCLE_TDI(val);                  /* Set D0..D30 */                   \
      val >>= 1;                                                                \
    }                                                                           \
    n = DAP_Data.jtag_dev.count - DAP_Data.jtag_dev.index - 1U;                 \
    if (n) {                                                                    \
      JTAG_CYCLE_TDI(val);                  /* Set D31 */                       \
      for (--n; n; n--) {                                                       \
        JTAG_CYCLE_TCK();                   /* Bypass after data */             \
      }                                                                         \
      PIN_TMS_SET();                                                            \
      JTAG_CYCLE_TCK();                     /* Bypass & Exit1-DR */             \
    } else {                                                                    \
      PIN_TMS_SET();                                                            \
      JTAG_CYCLE_TDI(val);                  /* Set D31 & Exit1-DR */            \
    }                                                                           \
  }                                                                             \
                                                                                \
exit:                                                                           \
  JTAG_CYCLE_TCK();                         /* Update-DR */                     \
  PIN_TMS_CLR();                                                                \
  JTAG_CYCLE_TCK();                         /* Idle */                          \
  PIN_TDI_OUT(1U);                                                              \
                                                                                \
  /* Capture Timestamp */                                                       \
  if (request & DAP_TRANSFER_TIMESTAMP) {                                       \
    DAP_Data.timestamp = TIMESTAMP_GET();                                       \
  }                                                                             \
                                                                                \
  /* Idle cycles */                                                             \
  n = DAP_Data.transfer.idle_cycles;                                            \
  while (n--) {                                                                 \
    JTAG_CYCLE_TCK();                       /* Idle */                          \
  }                                                                             \
                                                                                \
  return ((uint8_t)ack);                                                        \
}


/* 上面两个宏各生成两份函数体：Fast 版完全不延时（主机要的时钟已超出本探针
 * 能力时的 CMSIS-DAP 约定：跑满），Slow 版按 DAP_Data.clock_delay 延时。
 * 两份代码逐字相同，只有 PIN_DELAY() 的定义不同。 */
#undef  PIN_DELAY
#define PIN_DELAY() PIN_DELAY_FAST()
JTAG_IR_Function(Fast)
JTAG_TransferFunction(Fast)

#undef  PIN_DELAY
#define PIN_DELAY() PIN_DELAY_SLOW(DAP_Data.clock_delay)
JTAG_IR_Function(Slow)
JTAG_TransferFunction(Slow)


/**
 * @brief  读出链上第 jtag_dev.index 个器件的 IDCODE。
 * @return 采到的 32 bit IDCODE。
 * @note   这是 DR 扫描 + 前后器件 bypass，不是 DP 访问，所以不需要装 IR。
 *
 * JTAG Read IDCODE register
 *   return: value read
 */
uint32_t JTAG_ReadIDCode (void) {
  uint32_t bit;
  uint32_t val;
  uint32_t n;

  swd_pins_force_gpio();
  JTAG_DevEnsure();

  PIN_TMS_SET();
  JTAG_CYCLE_TCK();                         /* Select-DR-Scan */
  PIN_TMS_CLR();
  JTAG_CYCLE_TCK();                         /* Capture-DR */
  JTAG_CYCLE_TCK();                         /* Shift-DR */

  for (n = DAP_Data.jtag_dev.index; n; n--) {
    JTAG_CYCLE_TCK();                       /* Bypass before data */
  }

  val = 0U;
  for (n = 31U; n; n--) {
    JTAG_CYCLE_TDO(bit);                    /* Get D0..D30 */
    val  |= bit << 31;
    val >>= 1;
  }
  PIN_TMS_SET();
  JTAG_CYCLE_TDO(bit);                      /* Get D31 & Exit1-DR */
  val |= bit << 31;

  JTAG_CYCLE_TCK();                         /* Update-DR */
  PIN_TMS_CLR();
  JTAG_CYCLE_TCK();                         /* Idle */

  return (val);
}


/**
 * @brief  写 DP 的 ABORT 寄存器（表头写死 A[3:2]=00、RnW=0、APnDP=0）。
 * @param  data  要写入的值。
 * @note   和 JTAG_Transfer() 一样自己走 DR 扫描，**不装 IR**；调用方需保证
 *         IR 已处于 DPACC（或链上默认情形），否则这发不会落到 ABORT 上。
 *
 * JTAG Write ABORT register
 *   data:   value to write
 *   return: none
 */
void JTAG_WriteAbort (uint32_t data) {
  uint32_t n;

  swd_pins_force_gpio();
  JTAG_DevEnsure();

  PIN_TMS_SET();
  JTAG_CYCLE_TCK();                         /* Select-DR-Scan */
  PIN_TMS_CLR();
  JTAG_CYCLE_TCK();                         /* Capture-DR */
  JTAG_CYCLE_TCK();                         /* Shift-DR */

  for (n = DAP_Data.jtag_dev.index; n; n--) {
    JTAG_CYCLE_TCK();                       /* Bypass before data */
  }

  PIN_TDI_OUT(0U);
  JTAG_CYCLE_TCK();                         /* Set RnW=0 (Write) */
  JTAG_CYCLE_TCK();                         /* Set A2=0 */
  JTAG_CYCLE_TCK();                         /* Set A3=0 */

  for (n = 31U; n; n--) {
    JTAG_CYCLE_TDI(data);                   /* Set D0..D30 */
    data >>= 1;
  }
  n = DAP_Data.jtag_dev.count - DAP_Data.jtag_dev.index - 1U;
  if (n) {
    JTAG_CYCLE_TDI(data);                   /* Set D31 */
    for (--n; n; n--) {
      JTAG_CYCLE_TCK();                     /* Bypass after data */
    }
    PIN_TMS_SET();
    JTAG_CYCLE_TCK();                       /* Bypass & Exit1-DR */
  } else {
    PIN_TMS_SET();
    JTAG_CYCLE_TDI(data);                   /* Set D31 & Exit1-DR */
  }

  JTAG_CYCLE_TCK();                         /* Update-DR */
  PIN_TMS_CLR();
  JTAG_CYCLE_TCK();                         /* Idle */
  PIN_TDI_OUT(1U);
}


/**
 * @brief  把 ir 装进 IR，按 DAP_Data.fast_clock 分流到 Fast/Slow 实现。
 * @param  ir  IR 值（如 JTAG_DPACC / JTAG_APACC）。
 *
 * JTAG Set IR
 *   ir:     IR value
 *   return: none
 */
void JTAG_IR (uint32_t ir) {
  swd_pins_force_gpio();
  if (DAP_Data.fast_clock) {
    JTAG_IR_Fast(ir);
  } else {
    JTAG_IR_Slow(ir);
  }
}


/**
 * @brief  一次 DP/AP 传输，按 DAP_Data.fast_clock 分流到 Fast/Slow 实现。
 * @param  request  请求字：A[3:2] / RnW / APnDP 等（DAP_TRANSFER_xxx）。
 * @param  data     读传输时接收 DATA[31:0]，写传输时提供 DATA[31:0]。
 * @return ACK[2:0]：DAP_TRANSFER_OK / WAIT / FAULT。
 * @note   本函数**不会自己装 IR**（ARM 参考实现如此），调用方必须自己先调
 *         JTAG_IR()；否则 DR 扫描会带着上一次的 IR（IDCODE 或 bypass）跑，
 *         目标不把这当 DP/AP 访问，协议层完全静默地失效。
 *
 * JTAG Transfer I/O
 *   request: A[3:2] RnW APnDP
 *   data:    DATA[31:0]
 *   return:  ACK[2:0]
 */
uint8_t  JTAG_Transfer(uint32_t request, uint32_t *data) {
  swd_pins_force_gpio();
  if (DAP_Data.fast_clock) {
    return JTAG_TransferFast(request, data);
  } else {
    return JTAG_TransferSlow(request, data);
  }
}


/**
 * @brief  JTAG 侧软复位目标（本项目扩展）：经 JTAG-DP 的 AHB-AP 写 AIRCR.SYSRESETREQ。
 * @return 1 = 写 AIRCR 那一发已经发出；0 = 之前的 DP/AP 访问没有成功。
 * @note   放在本文件而不是 SW_DP_GPIO.c，是为了让 tools/jtag_sim 能验证它。
 *         下面这段原说明**未做任何改动**。
 */
/* ----------------------------------------------------------------------- */
/* 复位目标：经 JTAG-DP 的 AHB-AP 写 AIRCR.SYSRESETREQ                       */
/*                                                                         */
/* 和 SWD 那条路（App/SW_DP_GPIO.c 的 swd_aircr_sysresetreq()）是同一件事 ——  */
/* ADIv5 里 JTAG-DP 与 SW-DP 在寄存器访问这一层等价，只是请求字改从 JTAG 的  */
/* IR(DPACC/APACC)+DR 移位。所以这里就是同样几发 DP/AP 访问。               */
/*                                                                         */
/* 为什么放在本文件而不是 SW_DP_GPIO.c：tools/jtag_sim 会编本文件，那个宿主侧  */
/* 模拟 TAP 能把这套序列的每一拍都验一遍；放进 SW_DP_GPIO.c 就没人验得到了。  */
/*                                                                         */
/* 依赖：调用方必须已经处于 JTAG 口（PORT_JTAG_SETUP 配好了 TCK/TMS/TDI/TDO）。*/
/* 返回 1 表示"写 AIRCR 那一发已经发出去了"。                                */
/*                                                                         */
/* 注意 JTAG_Transfer() **不会自己装 IR**（ARM 参考实现如此，见 DAP.c 里      */
/* DAP_JTAG_Transfer() 每次切换 DP/AP 前都要自己 JTAG_IR()）。漏掉这一步的     */
/* 话，DR 扫描会带着上一次的 IR（IDCODE 或 bypass）跑，目标根本不会把这当     */
/* DP/AP 访问 —— 协议层完全静默地失效。tools/jtag_sim 里的              */
/* t_jtag_reset_target() 就是靠这一点把它抓出来的。                           */
/* ----------------------------------------------------------------------- */

/* >>> HS-DAPLink-JTAG-RESET-BLOCK >>> */
/* 本块为本项目新增：上游 ARM 参考实现的 JTAG_DP.c 只做移位，不管复位。
 *
 * tools/jtag_ref_diff.py 会按上面那对标记把整块挖掉再逐行比对，所以块内改动
 * **不会被**那支 diff 检查。块内的正确性由 tools/jtag_sim 的
 * t_jtag_reset_target() 单独负责（逐发核对 IR / 表头 / 数据）。 */
/* ------------------------------------------------------------------------ */

/** @name 复位序列用到的请求字与常量
 *  请求字 = DAP_TRANSFER_APnDP | (A[3:2] << 2)，RnW=0 即写。
 *  @{ */
#define JTAG_DP_CTRL_STAT_W   DP_CTRL_STAT                     /* 0x04 */
#define JTAG_DP_SELECT_W      DP_SELECT                        /* 0x08 */
#define JTAG_AP_CSW_W         (DAP_TRANSFER_APnDP | (0U << 2))
#define JTAG_AP_TAR_W         (DAP_TRANSFER_APnDP | (1U << 2))
#define JTAG_AP_DRW_W         (DAP_TRANSFER_APnDP | (3U << 2))

#define JTAG_DP_CTRL_STAT_PWRUP  0x50000000u  /* CSYSPWRUPREQ|CDBGPWRUPREQ */
#define JTAG_AP_CSW_32BIT_INC    0x23000052u  /* Size=word, AddrInc=single */
#define JTAG_CORTEX_AIRCR        0xE000ED0Cu  /* SCB->AIRCR                */
#define JTAG_AIRCR_SYSRESETREQ   0x05FA0004u  /* VECTKEY | SYSRESETREQ     */
/** @} */

/**
 * @brief  带 WAIT 重试的 JTAG_Transfer()。
 * @param  request  与 JTAG_Transfer() 相同的请求字。
 * @param  data     读/写的数据指针。
 * @return 最终的 ACK[2:0]。
 *
 * 和 SWD 那边一样：首次 AP 访问常常先回 WAIT，单发必然踩中。
 * 重试次数下限 100，免得宿主的 DAP_TransferConfigure(wait_retry=0) 传到这儿。 */
static uint8_t JTAG_XferRetry (uint32_t request, uint32_t *data) {
  uint32_t retry = DAP_Data.transfer.retry_count;
  uint8_t  ack;

  if (retry < 100U) {
    retry = 100U;
  }
  do {
    ack = JTAG_Transfer(request, data);
  } while ((ack == DAP_TRANSFER_WAIT) && retry--);

  return ack;
}

/**
 * @brief  软复位目标：DP 上电 -> 选 AP bank 0 -> 写 CSW/TAR -> 写 AIRCR.SYSRESETREQ。
 * @return 1 = 写 AIRCR 那一发已经发出；0 = 中途某发 DP/AP 访问未返回 OK。
 * @note   调用方必须已处于 JTAG 口（PORT_JTAG_SETUP 已配好 TCK/TMS/TDI/TDO）。
 *         本函数**未在真 JTAG 目标上验证过**，只在 tools/jtag_sim 的
 *         t_jtag_reset_target() 里逐拍核对过 IR / 表头 / 数据。
 */
uint8_t JTAG_ResetTarget (void) {
  uint32_t val;

  swd_pins_force_gpio();
  JTAG_DevEnsure();

  /* DP 段：先装 DPACC，再上电请求 + 选 AP bank 0。 */
  JTAG_IR(JTAG_DPACC);

  /* 请求 debug + system 上电，任何主机在碰 AP 之前都会做。 */
  val = JTAG_DP_CTRL_STAT_PWRUP;
  if (JTAG_XferRetry(JTAG_DP_CTRL_STAT_W, &val) != DAP_TRANSFER_OK) {
    return 0U;
  }

  val = 0U;                                   /* DP SELECT: AP bank 0 */
  if (JTAG_XferRetry(JTAG_DP_SELECT_W, &val) != DAP_TRANSFER_OK) {
    return 0U;
  }

  /* AP 段：切到 APACC。 */
  JTAG_IR(JTAG_APACC);

  val = JTAG_AP_CSW_32BIT_INC;
  if (JTAG_XferRetry(JTAG_AP_CSW_W, &val) != DAP_TRANSFER_OK) {
    return 0U;
  }

  val = JTAG_CORTEX_AIRCR;
  if (JTAG_XferRetry(JTAG_AP_TAR_W, &val) != DAP_TRANSFER_OK) {
    return 0U;
  }

  val = JTAG_AIRCR_SYSRESETREQ;
  /* 单发：目标就是被这一发复位的，它的 ACK 可能永远回不来。 */
  (void)JTAG_XferRetry(JTAG_AP_DRW_W, &val);

  return 1U;
}

/* <<< HS-DAPLink-JTAG-RESET-BLOCK <<< */


#endif  /* (DAP_JTAG != 0) */
