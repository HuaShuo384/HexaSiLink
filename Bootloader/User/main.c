/**
 * @file    main.c
 * @brief   Bootloader 入口：上电判定 -> 跳应用 或 挂 U 盘等升级。
 *
 * 停在 Bootloader 的条件（任一成立）：
 *   1. TDI / PC3 上电对地短接（服务模式，连续 16 ms 低电平）
 *   2. BKP_DR1 = 0x0721（应用发 0x82 命令请求升级）
 *   3. 看门狗复位（应用跑飞的安全网）
 *   4. 0x4000 处的镜像头或 CRC32 校验不通过
 *
 * 升级流程：拖入 HSDAP DFU 镜像 -> 每 2 KB 块擦 8 页写 8 页 -> 头部长度覆盖
 * 的块全部到齐且 CRC 匹配 -> 停 1 s 等主机把剩余写命令发完 -> 软复位。
 * 复位后头部校验通过就跳 0x4100；跳线还插着的话会重新进 DFU，属预期。
 */

#include "ch32v30x.h"
#include "ch32v30x_rcc.h"
#include "ch32v30x_bkp.h"
#include "ch32v30x_pwr.h"
#include "debug.h"
#include "bl.h"
#include "vfat.h"
#include "usbd_core.h"
#include "usbd_msc.h"

#define NIB_OUT_PP   0x3u
#define NIB_IN_FLOAT 0x4u
#define NIB_IN_PU    0x8u

void usb_msc_init(void);


static uint32_t s_ms;

/* 启动判定记录：现场判断"为什么进了 DFU"用（OpenOCD 直接读这几个字）。
 * [0]=BKP_DR1 原值  [1]=RSTSCKR 原值  [2]=strap 命中/USB 已初始化
 * [3]=应用校验通过  [4]=降频后的 RCC->CFGR0  [5]=RCC->CFGR2 */
volatile uint32_t g_bl_boot_dbg[6];

/* ------------------------------------------------------------------ */
/* 复位原因 / 服务模式                                                 */
/* ------------------------------------------------------------------ */

static int strap_low(void)
{
    int i;
    int lows = 0;
    uint16_t dbg;

    /* PC3 / TDI 上拉输入；PA6（SWDIO 回读）也上拉，用来排除误触发：
     * 接着**未上电**的目标板时，目标输入脚的 ESD 二极管会把 TDI 钳在 ~0.6 V，
     * 读起来也是低电平。此时 SWDIO 同样被钳低，用它把这种情况排除掉。
     * 接的是上电目标时 SWDIO 有目标侧上拉，读高，不影响手动短接。
     *
     * CH32V30x 的 GPIO 与 STM32F1 同构：输入模式下 CNF=10 时，**由上拉/下拉
     * 由 ODR 选择**（ODR=1 上拉）。只写 CFGLR 不置 ODR 实际是下拉，
     * PC3 会被拉低、PA6 也恒低，短接检测因此永远失效。 */
    GPIOC->BSHR = (1u << BL_STRAP_BIT);
    GPIOA->BSHR = (1u << 6);
    GPIOC->CFGLR = (GPIOC->CFGLR & ~(0xFu << 12)) | (NIB_IN_PU << 12);
    GPIOA->CFGLR = (GPIOA->CFGLR & ~(0xFu << 24)) | (NIB_IN_PU << 24);
    Delay_Us(200);

    for (i = 0; i < 8; i++) {
        if (GPIOC->INDR & (1u << BL_STRAP_BIT)) {
            break;                          /* 任一次为高：没短接 */
        }
        lows++;
        Delay_Ms(2);
    }

    /* 诊断：BKP_DR2 = PA6 电平<<15 | 判定<<8 | 低电平次数。复位后仍可读。 */
    dbg = (uint16_t)((((GPIOA->INDR >> 6) & 1u) << 15) |
                     ((lows == 8 ? 1u : 0u) << 8) | (uint32_t)lows);
    BKP_WriteBackupRegister(BKP_DR2, dbg);

    return (lows == 8) && ((GPIOA->INDR & (1u << 6)) != 0u);
}

static int forced_service(void)
{
    uint32_t rst;
    uint16_t bkp;
    int forced = 0;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_PWR | RCC_APB1Periph_BKP, ENABLE);
    PWR_BackupAccessCmd(ENABLE);

    bkp = BKP_ReadBackupRegister(BKP_DR1);
    g_bl_boot_dbg[0] = bkp;
    if (bkp == BL_BKP_MAGIC) {
        BKP_WriteBackupRegister(BKP_DR1, 0u);
        forced = 1;
    }

    /* 复位标志必须无条件清掉：否则一次看门狗复位之后每次上电都会再进 DFU */
    rst = RCC->RSTSCKR;
    g_bl_boot_dbg[1] = rst;
    RCC->RSTSCKR |= RCC_RMVF;
    if (rst & (RCC_IWDGRSTF | RCC_WWDGRSTF)) {
        forced = 1;
    }
    return forced;
}

/* ------------------------------------------------------------------ */
/* 应用校验与跳转                                                      */
/* ------------------------------------------------------------------ */

static uint32_t crc32_flash(uint32_t addr, uint32_t len)
{
    uint32_t crc = 0xFFFFFFFFu;
    const uint8_t *p = (const uint8_t *)addr;

    while (len--) {
        crc ^= *p++;
        for (uint8_t i = 0; i < 8; i++) {
            crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
        }
    }
    return ~crc;
}

static int app_valid(void)
{
    const bl_header_t *h = (const bl_header_t *)BL_APP_HEADER_ADDR;

    if (h->magic != BL_IMG_MAGIC || h->hdr_ver != BL_IMG_HDR_VER) {
        return 0;
    }
    if (h->img_len == 0u || h->img_len > BL_APP_MAX_SIZE) {
        return 0;
    }
    return crc32_flash(BL_APP_START_ADDR, h->img_len) == h->img_crc;
}

/* 从软件中断里跳应用：启动文件的 mret 把执行权限降到了用户模式，
 * 用户模式下应用 handle_reset 里的 `csrw 0xbc0` / mstatus 写入都是非法指令
 * （实测 mcause=2, mepc 指向应用 handle_reset）。中断入口在 M 模式，
 * 从这里跳过去应用才能在 M 模式完成初始化。akaLink 也是这个做法。 */
void SW_Handler(void) __attribute__((interrupt("WCH-Interrupt-fast")));

void SW_Handler(void)
{
    __asm volatile("li a0, 0x4100");
    __asm volatile("jr a0");
}

static void jump_to_app(void)
{
    /* 让主机先看到断开，应用重新初始化 USB 时才能干净地重新枚举 */
    BL_USB_CTRL_REG &= ~BL_USB_DEV_PU_EN;
    NVIC_DisableIRQ(USBHS_IRQn);
    NVIC_ClearPendingIRQ(USBHS_IRQn);       /* 别把残留的 pending 带进应用的 USB 初始化 */
    SysTick->CTLR = 0;

    /* 把检测脚还原成复位默认的浮空输入，后面由应用自己配置 */
    GPIOC->CFGLR = (GPIOC->CFGLR & ~(0xFu << 12)) | (NIB_IN_FLOAT << 12);
    GPIOA->CFGLR = (GPIOA->CFGLR & ~(0xFu << 24)) | (NIB_IN_FLOAT << 24);

    NVIC_EnableIRQ(Software_IRQn);
    NVIC_SetPendingIRQ(Software_IRQn);

    for (;;) {
    }
}

/* ------------------------------------------------------------------ */
/* 主流程                                                              */
/* ------------------------------------------------------------------ */

static void board_init_min(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    Delay_Init();

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_GPIOC | RCC_APB2Periph_AFIO, ENABLE);

    /* PC2 = 目标复位 NMOS 栅极，低电平 = 释放（应用接手后也是这个状态） */
    GPIOC->CFGLR = (GPIOC->CFGLR & ~(0xFu << 8)) | (NIB_OUT_PP << 8);
    GPIOC->BCR = (1u << 2);

    /* PC11/PC12 = ACT/STA 指示灯，高电平灭；DFU 模式下 ACT 慢闪 */
    GPIOC->CFGHR = (GPIOC->CFGHR & ~(0xFu << 12) & ~(0xFu << 16))
                 | ((uint32_t)NIB_OUT_PP << 12)
                 | ((uint32_t)NIB_OUT_PP << 16);
    GPIOC->BSHR = (1u << 11) | (1u << 12);
}

int main(void)
{
    int service;

    board_init_min();

    service = forced_service();
    if (strap_low()) {
        service = 1;
        g_bl_boot_dbg[2] = 1;
    }
    if (app_valid()) {
        g_bl_boot_dbg[3] = 1;
    }

    if (!service && g_bl_boot_dbg[3] != 0u) {
        jump_to_app();
    }

    /* 服务模式：挂 U 盘。PC3 保持输入上拉，不再驱动。 */
    vfat_init();
    usb_msc_init();
    g_bl_boot_dbg[2] |= 0x100u;


    for (;;) {
        usbd_msc_polling(0);

        if (vfat_consume_write()) {
            s_ms = 0;                        /* 重新计时：最后一次写入之后 1 s 生效 */
        }
        if (vfat_image_ok() && s_ms >= 1000u) {
            /* 校验通过：直接走与上电相同的 M 模式软中断跳转。
             * 实测"编程后 NVIC_SystemReset 再启动"在本板上会卡死，
             * 而跳转路径已验证（工厂镜像上电即走这条）。 */
            jump_to_app();
        }

        /* ACT 慢闪：进入服务模式的唯一视觉提示 */
        if ((s_ms % 1000u) < 500u) {
            GPIOC->BCR = (1u << 11);
        } else {
            GPIOC->BSHR = (1u << 11);
        }

        Delay_Ms(1);
        s_ms++;
    }
}
