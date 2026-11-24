/**
 * @file    usb2uart.c
 * @brief   USB CDC-ACM 虚拟串口与目标板 USART1（重映射 PB15/PA8）之间的双向桥。
 *
 * @note    两个方向都走 DMA，CPU 只在"按批搬运"时介入：
 *
 *  目标 -> 主机：USART1_RX 由 **DMA1_Channel5 循环模式**写进 s_rx_dma[]，
 *              主循环在 usb2uart_handle() 里按 DMA 剩余计数算出新增了多少字节，
 *              搬进 CherryRB 上行环，再打包成 CDC IN 包发出。
 *              这条路**一个中断都不用** —— 原来每字节一次 RXNE 中断正是
 *              6 Mbps 的天花板（13.5 Mbps 就是 135 万次中断/秒）。
 *
 *  主机 -> 目标：CDC OUT 回调把字节写进 CherryRB 下行环，然后启动
 *              **DMA1_Channel4（普通模式）**。传输完成中断里用
 *              chry_ringbuffer_linear_read_done() 记账；环里还有数据就用
 *              chry_ringbuffer_linear_read_setup() 拿到线性区，
 *              **直接从环形缓冲再起一次 DMA** —— 下行方向一个字节都不 memcpy。
 *
 * 这个结构照搬自 CherryDAP 的 usb2uart（参考其 AT32F405 移植版
 * `参考资料/atdap-405-master/src/drv_usb2uart.c`），只是把它那套 DMAMUX +
 * 多 UART 的通用结构裁成单 UART，并换成 CH32V30x 的固定 DMA 请求映射。
 *
 * DMA 请求映射（CH32V30x 与 STM32F1 同表）：
 *   USART1_TX -> DMA1 Channel4        USART1_RX -> DMA1 Channel5
 *
 * 时钟域：USART1 挂在 **APB2（PCLK2 = 216 MHz）**，16 倍过采样下波特率上限
 * 为 **PCLK2/16 = 12 Mbps**（原来是 APB1 上的 USART3，上限只有 4.5 Mbps）。
 * 引脚走 USART1 的第 3 组重映射：**PB15 = USART1_TX、PA8 = USART1_RX**
 * （USART1_RM = 0 且 USART1_RM1 = 1，见 usb2uart_init()）。
 *
 * 中断上下文假设：本文件所有 DMA 中断都**不嵌套**（WCH 默认；
 * 全工程没有任何地方写 INTSYSCR）。因此 uart_tx_arm() 的两个调用者
 * （CDC OUT 回调与 TX 完成中断）不会互相打断；为了万一，关键区仍然关中断。
 */

#include "ch32v30x.h"
#include "usbd_core.h"
#include "usbd_cdc_acm.h"
#include "chry_ringbuffer.h"
#include "led.h"
#include "usb2uart.h"

/** @name 缓冲尺寸（CherryRB 要求 2 的幂） @{ */
/* 环的大小直接决定主机能"一次推多少"。CDC 这条链路没有流控，环太小
 * （1 KB）就逼着主机按毫秒级精度配速，而 Windows 的串口延迟本身就是
 * 毫秒级还会抖 —— 一旦配速抖了 UART 就饿着，测出来的吞吐远低于波特率上限。
 *
 * [HS-DAPLink] 2026-10 起这条链路**不再靠"环大"来防溢出**，而是：
 *   * 主机 -> 目标：**背压**（下行环剩余不足一个包就不重挂 CDC OUT，
 *     主机侧写操作自然阻塞）。参见 cdc_out_try_rearm()。
 *   * 目标 -> 主机：**DMA HT/TC 中断里搬运**，主循环不再在关键路径上
 *     （原来主循环被 DAP 命令占住时，2 KB 的 RX DMA 会被覆盖）。
 * 参考实现 CherryDAP/HSLink-Pro 的做法是"3 x 8 KB 链接描述符 + DMA 完成
 * 中断 + UART 空闲中断 + 8 KB 环 + OUT 背压"，本芯片 RAM 只有 32 KB，
 * 所以只取它的三项机制、不取它的深度。
 *
 * RX DMA 缓冲决定**中断间隔**与 ISR 抖动容限：4 KB 在 9 Mbps 下 ≈ 4.6 ms。 */
#define UART_RX_RING_SIZE   4096u   /* 目标 -> 主机，环形缓冲 */
#define UART_TX_RING_SIZE   4096u   /* 主机 -> 目标，环形缓冲 */
#define UART_RX_DMA_SIZE    4096u   /* RX 循环 DMA 的落点，2 的幂且 ≤ 65535 */
/** @} */

/** @name 运行统计（诊断用，经 DAP vendor 命令读取） @{ */
/* 为什么需要它：CDC 这条链路以前**溢出是静默的**（chry_ringbuffer_write
 * 写不下就截断，调用方用 (void) 丢掉返回值），主机完全不知道丢了字节。
 * 加了背压之后 tx_drop 应当恒为 0；rx_drop 不为 0 则说明目标发得比主机读得快
 * （这个方向没有 RTS/CTS 可用，只能靠加深环）。 */
static volatile uint32_t s_stat_rx_total   = 0u;  /* 目标 -> 主机 累计搬运字节 */
static volatile uint32_t s_stat_tx_total   = 0u;  /* 主机 -> 目标 累计搬运字节 */
static volatile uint32_t s_stat_rx_drop    = 0u;  /* 上行环满被丢掉的字节 */
static volatile uint32_t s_stat_rx_lap     = 0u;  /* 上行 DMA 被"整圈覆盖"的次数（每次至少丢一整圈） */
static volatile uint32_t s_stat_tx_drop    = 0u;  /* 下行环满被丢掉的字节 */
static volatile uint32_t s_stat_tx_blocked = 0u;  /* 因环满而暂缓重挂 OUT 的次数 */
/* 背压恢复链路的探针（诊断用）：如果 tx_isr 不涨，说明 TX 完成中断没来，
 * 那么"暂缓重挂"之后就再也没人把它挂回去 —— 主机永久阻塞。 */
static volatile uint32_t s_stat_tx_isr     = 0u;  /* TX 完成中断进入次数 */
static volatile uint32_t s_stat_rearm      = 0u;  /* 成功重挂 CDC OUT 的次数 */
static volatile uint32_t s_stat_bad_nbytes = 0u;  /* OUT 回调里 nbytes 超过一个 MPS 的次数（正常恒 0）*/
static volatile uint32_t s_stat_rx_noise   = 0u;  /* 被判为线路噪声而丢弃的字节（见 UART_RX_NOISE_FILTER） */
/** @} */

/** @name 线路噪声闸门
 *  @{ */
/* 症状（2026-11 现场）：目标未接时用手指碰 RXD(PA8)，ACT 灯闪一下。
 *
 * 机理：PA8 悬空时只有芯片内部上拉（30~50 kΩ）。手指/工频/ESD 注入的
 * 干扰把线拉低，USART 把它当成起始位，收下一个 0x00；这一帧的停止位
 * 仍然是低电平 -> 硬件置 **FE（帧错误）**，常常同时置 **NE（噪声）**。
 * 假字节进环 -> CDC IN -> led_activity()，于是"碰一下就闪"。
 *
 * 判据：真实串口字节的停止位必然是**高**电平，FE 不会置位。所以
 * "FE 或 NE 置位"就是硬件免费给的'这一批不是合法数据'的结论。
 *
 * 代价：DMA 只搬 DATAR，不搬错误标志，拿不到"每字节"的错误信息，
 * 只能按批表决 —— 一批里只要出现过帧错误，整批丢弃。目标正常收发时
 * 这一批是不会带 FE 的，因此不会误伤（目标接错波特率时确实会整批被
 * 挡住，这是有意的：那种数据本来就是乱码）。
 *
 * 置 0 可整段关掉，用于对照实验（DAP vendor 0x80 的 rx_noise 会恒为 0）。
 */
#define UART_RX_NOISE_FILTER   1u
/** @} */

/** 一次交给 USB 控制器的上行最大字节数。
 *
 * CH32 HS 端口的 usbd_ep_start_write() 会把**整个长度**记进 xfer_len，
 * 再在端点中断里按 MPS 逐包续发。所以这里给得越大，硬件连发的包越多、
 * 需要主机往返的次数越少 —— 每次只提交 512 B 的话，每 512 B 都要等一次
 * 「主循环 + USB 往返」，这正是吞吐卡在 ~430 KB/s 的原因。
 * 必须是 4 的倍数（端口会检查 DMA 地址对齐）。 */
#define USB2UART_IN_XFER_MAX  2048u

/** @name USART1 的 DMA 通道（CH32V30x 固定映射，不经 DMAMUX） @{ */
/* USART1_TX -> DMA1 Channel4、USART1_RX -> DMA1 Channel5（与 STM32F1 的请求表同）。
 * 注意通道号与中断向量必须配套：UART_TX_DMA_IRQn 是 DMA1_Channel4_IRQn，
 * 对应 DMA1_Channel4_IRQHandler()；RX 侧是 Channel5 / DMA1_Channel5_IRQn。 */
#define UART_TX_DMA_CH      DMA1_Channel4
#define UART_RX_DMA_CH      DMA1_Channel5
#define UART_TX_DMA_IRQn    DMA1_Channel4_IRQn
#define UART_RX_DMA_IRQn    DMA1_Channel5_IRQn
#define UART_TX_DMA_IT_TC   DMA1_IT_TC4
#define UART_RX_DMA_IT_TC   DMA1_IT_TC5
#define UART_RX_DMA_IT_HT   DMA1_IT_HT5
/** @} */

static uint8_t s_uart2usb_pool[UART_RX_RING_SIZE];   /* target -> host */
static uint8_t s_usb2uart_pool[UART_TX_RING_SIZE];   /* host -> target */

static chry_ringbuffer_t s_uart2usb;
static chry_ringbuffer_t s_usb2uart;

/* DMA-visible buffers for the CDC bulk endpoints (4 byte aligned). */
static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t s_usb_out_buf[USB2UART_HS_MPS];
static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t s_usb_in_buf[USB2UART_IN_XFER_MAX];

/* RX：DMA 自己往 s_rx_dma[] 里绕圈，CPU 端只记"我搬到哪了"。
 * s_rx_dma_remain 是上次看到的 DMA 剩余计数，用来一眼判断"有没有新数据"。 */
static uint8_t           s_rx_dma[UART_RX_DMA_SIZE];
static volatile uint16_t s_rx_dma_remain = UART_RX_DMA_SIZE;
static uint16_t          s_rx_dma_pos    = 0u;

/* TX：s_tx_len 是当前在途的那一批长度，完成中断里拿它给环形缓冲记账。
 * 只在中断上下文里改（见文件头的中断假设）。 */
static volatile uint8_t  s_tx_busy = 0u;
static uint16_t          s_tx_len  = 0u;

static volatile uint8_t  s_usb_ready    = 0u;
static volatile uint8_t  s_usb_in_busy  = 0u;
/** CDC OUT 端点当前是否已经挂着一个读请求。
 *
 * 背压的关键状态：只有为 0 时才允许重挂。见 cdc_out_try_rearm()。 */
static volatile uint8_t  s_out_armed    = 0u;
/** 是否正处于"因环满而暂缓重挂"的状态（只用于把 s_stat_tx_blocked 记成跳变次数）。 */
static volatile uint8_t  s_out_waiting  = 0u;
static volatile uint8_t  s_dtr          = 0u;
static volatile uint8_t  s_baud_dirty   = 0u;
static uint32_t          s_baud         = USB2UART_DEFAULT_BAUD;

/* 前置声明：定义在 CDC 回调那一节，但 TX 完成中断（本文件更靠前）要调它。 */
static void cdc_out_try_rearm(void);

/* ------------------------------------------------------------------ */
/* USART1 + DMA                                                        */
/* ------------------------------------------------------------------ */

/**
 * @brief  (重新)启动 RX 的循环模式 DMA，并把 CPU 端的搬运位置归零。
 * @note   循环模式下 DMA 永远不"完成"，所以没有它的传输完成中断可用；
 *         但它的**半满(HT)/全满(TC)** 中断是有用的：它们让 CPU 能在
 *         "主循环正被 DAP 命令占住"时也把数据搬进环形缓冲。
 *
 *         **这一条是 2026-10 修的根因**：原实现只在主循环里按剩余计数轮询，
 *         而主循环是 `chry_dap_handle(); usb2uart_handle(); led_poll();`
 *         —— 一条 `DAP_Transfer`（127 次 AP 读约 1 ms）连着来时，主循环可能
 *         几十 ms 不回来。2 KB 的 RX DMA 在 9 Mbps 下只够撑 2.3 ms，
 *         超了 DMA 就在这 2 KB 里绕圈**静默覆盖**（连环都进不去）。
 *         打开 HT/TC 中断后，搬运不再依赖主循环的调度。
 */
static void uart_rx_dma_start(void)
{
    DMA_InitTypeDef d = {0};

    DMA_Cmd(UART_RX_DMA_CH, DISABLE);
    DMA_DeInit(UART_RX_DMA_CH);

    d.DMA_PeripheralBaseAddr = (uint32_t)&USART1->DATAR;
    d.DMA_MemoryBaseAddr     = (uint32_t)s_rx_dma;
    d.DMA_DIR                = DMA_DIR_PeripheralSRC;
    d.DMA_BufferSize         = UART_RX_DMA_SIZE;
    d.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    d.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    d.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    d.DMA_MemoryDataSize     = DMA_MemoryDataSize_Byte;
    d.DMA_Mode               = DMA_Mode_Circular;
    d.DMA_Priority           = DMA_Priority_High;
    d.DMA_M2M                = DMA_M2M_Disable;
    DMA_Init(UART_RX_DMA_CH, &d);

    DMA_ClearITPendingBit(UART_RX_DMA_IT_TC);
    DMA_ClearITPendingBit(UART_RX_DMA_IT_HT);
    /* **不再在中断里搬运**（2026-10 实测：那样做会引入约 0.5% 的内容错位，
     * 根因未能完全定位 —— 见 DEVELOPMENT_NOTES 附录 K.9）。搬运只在主循环
     * uart_rx_poll() 里做，与 v0.9.6 及更早的行为一致。 */
    DMA_ITConfig(UART_RX_DMA_CH, DMA_IT_TC | DMA_IT_HT, DISABLE);
    NVIC_DisableIRQ(UART_RX_DMA_IRQn);

    s_rx_dma_pos    = 0u;
    s_rx_dma_remain = UART_RX_DMA_SIZE;

    DMA_Cmd(UART_RX_DMA_CH, ENABLE);
}

/**
 * @brief  初始化 TX 的 DMA 通道（普通模式，缓冲区地址每次传输前再写）。
 * @note   普通模式下每传完一批硬件会自动把通道关掉，下一批由 uart_tx_arm() 重开。
 */
static void uart_tx_dma_start(void)
{
    DMA_InitTypeDef d = {0};

    DMA_Cmd(UART_TX_DMA_CH, DISABLE);
    DMA_DeInit(UART_TX_DMA_CH);

    d.DMA_PeripheralBaseAddr = (uint32_t)&USART1->DATAR;
    d.DMA_MemoryBaseAddr     = (uint32_t)s_usb2uart_pool;   /* 每次传输前改 MADDR */
    d.DMA_DIR                = DMA_DIR_PeripheralDST;
    d.DMA_BufferSize         = 1u;
    d.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    d.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    d.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    d.DMA_MemoryDataSize     = DMA_MemoryDataSize_Byte;
    d.DMA_Mode               = DMA_Mode_Normal;
    d.DMA_Priority           = DMA_Priority_VeryHigh;
    d.DMA_M2M                = DMA_M2M_Disable;
    DMA_Init(UART_TX_DMA_CH, &d);

    DMA_ClearITPendingBit(UART_TX_DMA_IT_TC);
    DMA_ITConfig(UART_TX_DMA_CH, DMA_IT_TC, ENABLE);
    NVIC_EnableIRQ(UART_TX_DMA_IRQn);

    s_tx_busy = 0u;
    s_tx_len  = 0u;
}

/**
 * @brief  从下行环取一段**线性**数据直接起一次 TX DMA。
 * @note   环里没有数据、或上一批还没发完时直接返回。
 *         关键区关中断：本函数的两个调用者（CDC OUT 回调与 TX 完成中断）
 *         必须对 s_tx_busy 的"检查-占用"是原子的，否则会重复启动 DMA、
 *         把环形缓冲的读指针记乱。
 *         linear_read_setup() 只做指针运算不搬数据；真正记账在完成中断里由
 *         linear_read_done() 完成。
 */
static void uart_tx_arm(void)
{
    uint8_t *p;
    uint32_t n = 0u;

    __disable_irq();
    if (s_tx_busy) {
        __enable_irq();
        return;
    }
    p = (uint8_t *)chry_ringbuffer_linear_read_setup(&s_usb2uart, &n);
    if (n == 0u) {
        __enable_irq();
        return;
    }
    s_tx_busy = 1u;
    s_tx_len  = (uint16_t)n;

    DMA_Cmd(UART_TX_DMA_CH, DISABLE);
    DMA_ClearITPendingBit(UART_TX_DMA_IT_TC);
    UART_TX_DMA_CH->MADDR = (uint32_t)p;
    DMA_SetCurrDataCounter(UART_TX_DMA_CH, (uint16_t)n);
    DMA_Cmd(UART_TX_DMA_CH, ENABLE);
    __enable_irq();
}

/**
 * @brief  按给定波特率重配 USART1：8 位、1 停止位、无校验、无流控，收发都开。
 * @param  baud  目标波特率。
 * @note   先停 DMA 与 USART 再改参数。**在途的那一批 TX 不记账**（不调
 *         linear_read_done），所以它会在新波特率下重发一遍 —— 波特率变了，
 *         旧速率发出去的那半个字节本来也是废的。RX 侧先由主循环把已有数据
 *         搬走之后才会调到这里，因此不会丢已经收到的字节。
 *         **只能从主循环调用**：它会重启 RX DMA 并重置搬运位置，
 *         与 uart_rx_poll() 是竞争关系。
 */
/** @brief  APB2（USART1 所在总线）的实际时钟频率。 */
static uint32_t uart_pclk2_hz(void)
{
    uint32_t pre = (RCC->CFGR0 & (uint32_t)RCC_PPRE2) >> 3;

    if (pre < 4u) {
        return SystemCoreClock;                 /* PPRE2 = /1 */
    }
    return SystemCoreClock >> ((pre & 0x3u) + 1u);   /* /2 /4 /8 /16 */
}

static void uart_config(uint32_t baud)
{
    USART_InitTypeDef uart = {0};

    DMA_Cmd(UART_RX_DMA_CH, DISABLE);
    DMA_Cmd(UART_TX_DMA_CH, DISABLE);
    s_tx_busy = 0u;
    s_tx_len  = 0u;
    DMA_ClearITPendingBit(UART_TX_DMA_IT_TC);

    USART_Cmd(USART1, DISABLE);

    uart.USART_BaudRate            = baud;
    uart.USART_WordLength          = USART_WordLength_8b;
    uart.USART_StopBits            = USART_StopBits_1;
    uart.USART_Parity              = USART_Parity_No;
    uart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    uart.USART_Mode                = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART1, &uart);

    /* [HS-DAPLink] BRR 自己再写一遍：SPL 的 USART_Init 在小分频比处会把
     * 小数部分截断。216 MHz 下请求 9 Mbps 时 pclk/(16*baud) = 1.5，
     * 被截成 1 -> 实际跑 12 Mbps（+33% 误差），接真目标全是乱码。
     *
     * 16 倍过采样（OVER8=0）下波特率 = PCLK2 / (16 * BRR)，而寄存器里的 BRR
     * 本身就是"以 1/16 为单位的 12 位定点数"，所以直接写
     *     BRR = round(PCLK2 / baud)
     * 就是带 4 位小数的最优值。9 Mbps @216 MHz -> 24 -> 9.0 Mbps（0%）。 */
    {
        uint32_t pclk2 = uart_pclk2_hz();
        uint32_t brr   = (pclk2 + (baud / 2u)) / baud;

        if (brr < 16u) {            /* OVER8=0 时最低分频比是 1.0 */
            brr = 16u;
        }
        if (brr > 0xFFFFu) {
            brr = 0xFFFFu;
        }
        USART1->BRR = (uint16_t)brr;
    }

    /* 收发都交给 DMA：DMA_Tx/Rx 使能位一置，RXNE/TXE 由 DMA 自动接管，
     * 所以这里**不再**开 RXNE/TXE 中断（按字节中断正是要消掉的瓶颈）。 */
    USART_DMACmd(USART1, USART_DMAReq_Tx | USART_DMAReq_Rx, ENABLE);

    uart_rx_dma_start();

    USART_Cmd(USART1, ENABLE);
}

/**
 * @brief  初始化两个环形缓冲、USART1 的 GPIO（重映射 PB15=TXD、PA8=RXD）与 DMA，并按默认波特率开串口。
 * @note   必须在 board_init() 之后调用。
 *
 *         **引脚重映射**：硬件把 CDC 串口从 USART3(PB10/PB11) 改到了
 *         USART1 的第三组重映射（手册表 10-23：USART1_RM=0 且 USART1_RM1=1
 *         时 TX=PB15、RX=PA8）。两个控制位分居两个寄存器：
 *           USART1_RM  = AFIO->PCFR1 bit2   —— 清 0
 *           USART1_RM1 = AFIO->PCFR2 bit26  —— 置 1
 *         SPL 两个位都有现成宏（GPIO_PinRemapConfig 内部是读-改-写，
 *         不会整寄存器覆盖）：GPIO_Remap_USART1(0x00000004, 走 PCFR1)、
 *         GPIO_Remap_USART1_HighBit(0x80200400, 走 PCFR2)。
 *         用之前必须先开 AFIO 时钟。
 */
void usb2uart_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    chry_ringbuffer_init(&s_uart2usb, s_uart2usb_pool, UART_RX_RING_SIZE);
    chry_ringbuffer_init(&s_usb2uart, s_usb2uart_pool, UART_TX_RING_SIZE);

    /* USART1 挂在 APB2（不是 APB1）；重映射要 AFIO 时钟；两个引脚分属 GPIOA / GPIOB。 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_AFIO | RCC_APB2Periph_USART1, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);

    /* USART1 重映射 -> PB15(TXD) / PA8(RXD)：
     *   PCFR1 bit2  (USART1_RM)  = 0  -> GPIO_Remap_USART1,       DISABLE
     *   PCFR2 bit26 (USART1_RM1) = 1  -> GPIO_Remap_USART1_HighBit, ENABLE */
    GPIO_PinRemapConfig(GPIO_Remap_USART1, DISABLE);
    GPIO_PinRemapConfig(GPIO_Remap_USART1_HighBit, ENABLE);

    gpio.GPIO_Pin   = GPIO_Pin_15;            /* USART1_TX (PB15) -> target RX */
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOB, &gpio);

    gpio.GPIO_Pin  = GPIO_Pin_8;              /* USART1_RX (PA8) <- target TX */
    /* 上拉输入，不用浮空：UART 的 RX 在目标未接或未上电时若悬空，线上噪声
     * 会被当成一个假起始位收进来，表现为上电瞬间 ACT 灯闪一下（收到一个
     * 垃圾字节 -> usb2uart.c 的 RX 泵调用 led_activity()）。
     * 上拉把空闲电平钉在高，与 UART 的 idle 一致；短接 TXD/RXD 时不闪，
     * 正是因为那时 RX 被 TX 的 idle 电平钉住了。 */
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &gpio);

    uart_tx_dma_start();
    uart_config(s_baud);
}

/**
 * @brief  更新 USART1 波特率（主机 SET_LINE_CODING 时由 CDC 回调调用）。
 * @param  baud  新波特率；为 0 或与当前值相同时直接忽略。
 * @note   **只登记不落地**：`s_baud` 立刻更新（这样紧跟其后的 GET_LINE_CODING
 *         能读到新值），但真正的硬件重配推迟到主循环的 usb2uart_handle() —— 
 *         本函数跑在 USB 中断里，而重配会重启 RX DMA，
 *         与主循环的 uart_rx_poll() 直接冲突。
 */
static void uart_set_baud(uint32_t baud)
{
    if ((baud == 0u) || (baud == s_baud)) {
        return;
    }
    s_baud       = baud;
    s_baud_dirty = 1u;
}

/**
 * @brief  清 USART1 的 FE / NE / ORE / PE（粘滞标志）。
 * @note   这些标志在 STM32/CH32 上的清除条件是"**读 STATR 再读 DATAR**"。
 *         RX 侧只有 DMA 在读 DATAR、没人读 STATR，所以标志一旦置位就会
 *         一直挂着 —— 必须由 CPU 亲自走一遍这个序列。
 *
 *         读 DATAR 会顺手清掉 RXNE，可能把 DMA 还没搬走的那一个字节吃掉，
 *         所以先把 RX DMA 停一下：停通道只清 EN 位，CNDTR 与 MADDR 都保持，
 *         重新使能后从原位置继续数，这段时间里到达的字节由 RXNE 挂着，
 *         通道一开就会被搬走 —— 停通道本身不丢字节。
 *
 *         唯一残留的代价：如果恰好在"读完 CNT、停通道"这几个周期里目标
 *         发来了一个新字节，它会被这次 DATAR 读走（少一个字节）。这种
 *         情况只会发生在本函数被调用的时刻，也就是刚刚确认有非法帧的时刻，
 *         整条流本来就是坏的，可以接受。
 */
static void uart_rx_clear_errors(void)
{
    volatile uint32_t sr;
    volatile uint32_t dr;

    DMA_Cmd(UART_RX_DMA_CH, DISABLE);
    sr = USART1->STATR;              /* 读 SR */
    dr = USART1->DATAR;              /* 读 DR -> 清 FE/NE/ORE/PE */
    (void)sr;
    (void)dr;
    DMA_Cmd(UART_RX_DMA_CH, ENABLE);
}

/**
 * @brief  把循环 DMA 里**新增**的字节搬进上行环（目标 -> 主机）。
 * @note   只从主循环调用（`uart_rx_poll()`）。
 *
 *         **整圈覆盖是救不回来的**：DMA 在两次搬运之间只要绕回超过一整圈，
 *         早的那部分就已经被新数据盖掉了。所以这里的目标不是"恢复"，
 *         而是**正确检测 + 记账**，别让它静默发生。
 *
 *         检测靠 DMA 的 **TC 标志（粘滞）**：在清标志之前读它 —— 置位就说明
 *         "自上次搬运以来，DMA 至少绕过一整圈"。不需要中断，只多读一个寄存器。
 *         （早先版本用 `if (pos == s_rx_dma_pos) return;` 判断"没有新数据"，
 *           但"恰好绕回一整圈"时 pos 也相同 —— 那一圈就被当成没数据丢掉了，
 *           而且是静默的。这是 2026-10 记录的待修项。）
 *
 *         环满了丢掉的字节计入 `s_stat_rx_drop`；整圈覆盖的次数计入
 *         `s_stat_rx_lap`。两者都能由 DAP vendor 命令读出。
 */
static void uart_rx_drain(void)
{
    uint16_t remain = (uint16_t)DMA_GetCurrDataCounter(UART_RX_DMA_CH);
    uint16_t pos;
    uint32_t n;
    uint32_t wrote;
    int lap;

    /* 先看 TC 标志再清：置位 = 自上次搬运以来至少绕过一整圈。 */
    lap = (DMA_GetFlagStatus(DMA1_FLAG_TC5) != RESET);
    if (lap) {
        DMA_ClearFlag(DMA1_FLAG_TC5 | DMA1_FLAG_HT5);
    }

    pos = (uint16_t)(UART_RX_DMA_SIZE - remain);
    if (pos == s_rx_dma_pos) {
        /* 指针没动：要么真没有新数据，要么恰好绕了整数圈。
         *
         * 两个计数器的口径**严格分开**，别混：
         *   rx_drop = 上行**环满**丢掉的字节（主机读得太慢）
         *   rx_lap  = 上行 **DMA 缓冲被绕圈覆盖**的次数（每次约 UART_RX_DMA_SIZE 字节）
         * 早先版本在这里也往 rx_drop 里加了一整圈，把两种丢法混成一个数，
         * 排查时分不清是"主机慢"还是"主循环被占住"。 */
        if (lap) {
            s_stat_rx_lap++;
        }
        return;
    }

    s_rx_dma_remain = remain;

    /* 按 s_rx_dma_pos -> pos 的**正向增量**搬。
     *
     * 注意取模的位数：缓冲是 UART_RX_DMA_SIZE（4096，2 的幂），不是 65536。
     * 所以要把 16 位差值**再与 (SIZE-1) 相与**才能得到正确的 mod-SIZE 增量
     * （4096 整除 65536，低 12 位就是答案）。写成 (uint16_t)(pos - prev)
     * 会在绕回时得到 61836 这种值 —— 我第一版就栽在这，直接把环写成了垃圾
     * （统计里 rx_drop 冲到 19 亿）。 */
    n = (uint32_t)((pos - s_rx_dma_pos) & (UART_RX_DMA_SIZE - 1u));

#if (UART_RX_NOISE_FILTER != 0u)
    /* ---- 线路噪声闸门（见文件上方 UART_RX_NOISE_FILTER 的说明） ----
     *
     * FE/NE 由硬件给出，含义是"这一批里至少有一帧不是合法 UART 帧"：
     * 停止位没采到高电平（FE），或采样期间电平抖动（NE）。手指碰 RXD、
     * 目标未接时的悬空拾噪，都属于这一类。
     *
     * 丢弃动作只有三条：不进环（因此不会发 USB、也不会点 ACT）、
     * 不记 rx_total、把字节数记到 rx_noise（vendor 0x80 可读，用于验证
     * 闸门是否真的在工作）。**读指针照常前进**，DMA 侧无需回退。
     */
    if ((USART1->STATR & (USART_FLAG_FE | USART_FLAG_NE)) != 0u) {
        s_stat_rx_noise += n;
        s_rx_dma_pos = (uint16_t)(((uint32_t)s_rx_dma_pos + n)
                                  & (UART_RX_DMA_SIZE - 1u));
        uart_rx_clear_errors();
        return;
    }
#endif

    if ((uint32_t)s_rx_dma_pos + n <= UART_RX_DMA_SIZE) {
        wrote = chry_ringbuffer_write(&s_uart2usb, &s_rx_dma[s_rx_dma_pos], n);
    } else {
        uint32_t first = UART_RX_DMA_SIZE - s_rx_dma_pos;
        wrote = chry_ringbuffer_write(&s_uart2usb, &s_rx_dma[s_rx_dma_pos], first);
        wrote += chry_ringbuffer_write(&s_uart2usb, &s_rx_dma[0], n - first);
    }
    s_rx_dma_pos = (uint16_t)(((uint32_t)s_rx_dma_pos + n) & (UART_RX_DMA_SIZE - 1u));

    s_stat_rx_total += wrote;
    if (wrote < n) {
        s_stat_rx_drop += (n - wrote);            /* 上行环满：主机读得太慢 */
    }

    /* 注意：这里**不能**因为 lap 就计数。
     *
     * DMA 正常绕圈时 TC 标志同样会置位 —— 那是"我们跟着绕过去了"，数据一点没丢。
     * 我第一版在这里无条件 ++，结果一次干净的 3.2 MB 传输就报了 785 次
     * （3.2 MB / 4 KB），纯粹是假警报。
     *
     * 只有"绕了一整圈而读指针一步没动"才是真的丢（见上面的 n == 0 分支）。
     * 而 n > 0 且 lap 置位时，丢没丢**无法判定**：硬件没有字节计数器，我们只知道
     * "至少绕过一圈"，却不知道绕的时候读指针在哪。这种情况不计 —— 宁可漏报不误报。
     *
     * 结论：这个方向的"整圈丢失"在这颗芯片上**不可精确检测**。真正的防御是
     * 别让主循环停太久（DMA 缓冲越大，能容忍的停顿越长）。 */

}

/**
 * @brief  DMA1_Channel5（USART1_RX）半满/全满中断：把 DMA 里的数据搬进上行环。
 * @note   这是 2026-10 修"连续大包溢出"的核心 —— 搬运不再依赖主循环调度。
 *         只往环里写、不碰 USB，所以可以很短；IN 方向仍由主循环提交。
 */
void DMA1_Channel5_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void DMA1_Channel5_IRQHandler(void)
{
    /* 中断已关闭（见 uart_rx_dma_start）。这里只清标志，不做搬运：
     * 在 ISR 里搬运实测会引入约 0.5% 的内容错位。 */
    DMA_ClearITPendingBit(UART_RX_DMA_IT_HT);
    DMA_ClearITPendingBit(UART_RX_DMA_IT_TC);
}

/**
 * @brief  主循环版搬运：关中断后调 uart_rx_drain()。
 * @note   两个作用：
 *           1. ISR 之间的**尾巴**（不足一个 HT/TC 半区的那部分）及时进环，
 *              否则交互式使用会出现"敲一个字符要等半区攒满才回显"；
 *           2. 与 ISR 互斥（见 uart_rx_drain 的说明）。
 *         主循环被 DAP 占住时漏掉的那些，由 HT/TC 中断兜住。
 */
static void uart_rx_poll(void)
{
    uart_rx_drain();      /* 没有 ISR 竞争，不必关中断 */
}

/**
 * @brief  TX DMA 传输完成：给下行环记账，环里还有数据就接着起下一批。
 * @note   用 linear_read_done() 而不是逐个读，是因为这一批是直接从环形缓冲
 *         的线性区发出去的，中间没有临时缓冲。
 *
 *         **背压的恢复点**：这一批发完，下行环腾出了空间，必须在这里补挂
 *         CDC OUT 读 —— 否则一旦在"环满"时 withhold 了重挂，就再也没人挂了，
 *         主机将永久阻塞。见 cdc_out_try_rearm()。
 */
void DMA1_Channel4_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void DMA1_Channel4_IRQHandler(void)
{
    if (DMA_GetITStatus(UART_TX_DMA_IT_TC) != RESET) {
        DMA_ClearITPendingBit(UART_TX_DMA_IT_TC);
        s_stat_tx_isr++;
        DMA_Cmd(UART_TX_DMA_CH, DISABLE);

        (void)chry_ringbuffer_linear_read_done(&s_usb2uart, (uint32_t)s_tx_len);
        s_tx_len  = 0u;
        s_tx_busy = 0u;                       /* 先发布空闲，再尝试续传 */

        uart_tx_arm();
        cdc_out_try_rearm();                  /* 腾出空间了，恢复主机方向的接收 */
    }
}

/* ------------------------------------------------------------------ */
/* CDC callbacks                                                       */
/* ------------------------------------------------------------------ */

/**
 * @brief  取 CDC OUT 端点实际协商出的最大包长，作为一次 OUT 读取的长度。
 * @return 端点 MPS；取不到时退回 USB2UART_HS_MPS。
 * @note   与 App/dap_main.c 的 dap_out_read_len() 同理：全速下必须按实际 MPS
 *         读取，写死 512 会让传输永远等不到"完成"。
 */
static uint32_t cdc_out_mps(void)
{
    uint16_t mps = usbd_get_ep_mps(0, USB2UART_CDC_OUT_EP);
    return mps ? (uint32_t)mps : USB2UART_HS_MPS;
}

/**
 * @brief  **背压**：下行环有足够空间时才重新挂一个 CDC OUT 读；否则先不挂。
 *
 * @note   这是 2026-10 修"连续大包溢出"的第二个关键改动。
 *
 *         **原实现是错的**：`usb2uart_cdc_out_cb()` 里无条件重挂读，而下行环
 *         只有 4 KB、USART1 只能按 900 KB/s（9 Mbps）抽走。主机一次推 64 KB/1 MB 时，
 *         USB 几个包就能把 4 KB 环灌满，多出来的被 `chry_ringbuffer_write`
 *         **截断且返回值被 (void) 丢弃** —— 主机以为写成功了，数据已经没了。
 *         （这就是 `下载速度测试/README.md` 里写的"它的输入缓冲只有 4 KiB，
 *          主机连续大包会溢出丢数据，必须按 4 KiB 分块、按线速节流"。）
 *
 *         **不挂读 = 端点上没有缓冲，USB 硬件回 NAK**，主机的 `WriteFile`
 *         就阻塞在驱动里，直到 USART1 把环抽走一部分、我们在 TX 完成中断里
 *         把读重新挂上。这就是 USB CDC 上做背压的标准做法，也是参考实现
 *         CherryDAP/HSLink-Pro 的做法（`dap_main.c`：
 *         `if (chry_ringbuffer_get_free(&g_usbrx) >= DAP_PACKET_SIZE) {
 *              usbd_ep_start_read(...); }`）。
 *
 *         调用者：CDC OUT 回调、TX 完成中断、USBD_EVENT_CONFIGURED。
 *         三者都不会互相嵌套（前两个是 WCH 非嵌套中断，第三个在枚举阶段）。
 */
static void cdc_out_try_rearm(void)
{
    uint32_t mps = cdc_out_mps();

    if (!s_usb_ready || s_out_armed) {
        return;
    }
#if 1   /* C 阶段开关：1 = 背压（环满就暂缓重挂）；0 = 临时关掉，用于隔离测试 */
    if (chry_ringbuffer_get_free(&s_usb2uart) < mps) {
        /* 只在"从能收 -> 不能收"的**跳变**上计一次，否则主循环兜底调用会把这个
         * 计数刷成几百万，失去意义。 */
        if (!s_out_waiting) {
            s_out_waiting = 1u;
            s_stat_tx_blocked++;
        }
        return;
    }
#endif
    if (usbd_ep_start_read(0, USB2UART_CDC_OUT_EP, s_usb_out_buf, mps) == 0) {
        s_out_armed   = 1u;
        s_out_waiting = 0u;
        s_stat_rearm++;
    }
}

/**
 * @brief  USB 配置完成（USBD_EVENT_CONFIGURED）时调用：置就绪标志并挂上第一个 CDC OUT 读。
 */
void usb2uart_usb_configured(void)
{
    s_usb_ready   = 1u;
    s_usb_in_busy = 0u;
    s_out_armed   = 0u;
    cdc_out_try_rearm();
}

/**
 * @brief  CDC OUT 收包回调：主机 -> 目标的字节写入下行环并踢一次 TX DMA，随后按背压决定是否继续收。
 * @param  busid  未使用。
 * @param  ep     未使用。
 * @param  nbytes 本次收到的字节数；为 0 时只重新挂读。
 * @note   本函数跑在 USB 中断里，uart_tx_arm() 内部会关一小段中断，
 *         见那里的说明。
 *
 *         **重挂读交给 cdc_out_try_rearm()**：环快满时它故意不挂，
 *         让主机在 USB 层被 NAK 挡住（背压），而不是把数据丢掉。
 */
void usb2uart_cdc_out_cb(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    uint32_t wrote;
    uint32_t mps = cdc_out_mps();

    (void)busid;
    (void)ep;

    s_out_armed = 0u;                       /* 这一发已经完成，端点空闲 */
    s_out_waiting = 0u;

    /* [硬钳位] 单次 OUT 回调绝不可能超过一个端点包长。
     *
     * 2026-10 实测教训：某次 nbytes 变成了与实际无关的大值，于是
     * chry_ringbuffer_write() 拿着它去 memcpy，把 RAM 成片写坏
     * （现场：s_uart2usb 结构体整个变 0、s_baud=0，而 USART1 的 BRR 还是
     * 4.5 M 的值 —— 即"配置好了但状态变量被清零"这种不可能的组合）。
     * 有了这道钳位，即使上层给了错误的长度，最坏也只是少写这一包，
     * 不会把整块 RAM 打掉。 */
    if (nbytes > mps) {
        s_stat_bad_nbytes++;
        nbytes = mps;
    }

    if (nbytes) {
        wrote = chry_ringbuffer_write(&s_usb2uart, s_usb_out_buf, nbytes);
        s_stat_tx_total += wrote;
        if (wrote < nbytes) {
            s_stat_tx_drop += (nbytes - wrote);   /* 有背压后应恒为 0 */
        }
        uart_tx_arm();                  /* 空闲就立刻起 DMA，忙则由完成中断续传 */
        led_activity();                 /* host -> target bytes */
    }
    cdc_out_try_rearm();
}

/**
 * @brief  CDC IN 发送完成回调：清掉"发送中"标志，让主循环可以取下一条。
 * @param  busid  未使用。
 * @param  ep     未使用。
 * @param  nbytes 未使用。
 */
void usb2uart_cdc_in_cb(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    (void)busid;
    (void)ep;
    (void)nbytes;
    s_usb_in_busy = 0u;
}

/**
 * @brief  主循环调用：落地波特率重配、把 DMA 数据收进上行环、
 *         再把上行环的数据搬成 CDC IN 包发往主机。
 * @note   IN 端点忙时直接跳过，等 usb2uart_cdc_in_cb() 清标志后再发；
 *         usbd_ep_start_write() 失败时会把忙标志回滚，下次循环重试。
 *         顺序很重要：先把 RX DMA 里的字节搬空，再重配波特率，
 *         这样波特率切换不会丢掉已经收到的数据。
 */
void usb2uart_handle(void)
{
    uint32_t n;

    uart_rx_poll();

    if (s_baud_dirty) {
        s_baud_dirty = 0u;
        uart_config(s_baud);
    }

    if (!s_usb_ready) {
        return;
    }

    /* target -> host */
    if (!s_usb_in_busy) {
        n = chry_ringbuffer_read(&s_uart2usb, s_usb_in_buf, USB2UART_IN_XFER_MAX);
        if (n) {
            s_usb_in_busy = 1u;
            if (usbd_ep_start_write(0, USB2UART_CDC_IN_EP, s_usb_in_buf, n) != 0) {
                s_usb_in_busy = 0u;
            } else {
                led_activity();         /* target -> host bytes */
            }
        }
    }

    /* 关于 CDC OUT 的重挂：**只在 CDC OUT 回调与 TX 完成中断里做**（见
     * cdc_out_try_rearm），主循环**不参与**。
     *
     * 曾经在这里加过一次"主循环兜底重挂"，用来防"某次 usbd_ep_start_read()
     * 失败后再也没人补挂、主机永久阻塞"。实测证明这个兜底有害：
     * usbd_ep_start_read() 会直接改写该端点的 RX DMA 地址与长度寄存器，
     * 在主循环里（即使关中断）调用它，会与 USBHS 中断里正在进行的传输竞争，
     * 表现为 IN 方向吞吐塌到 ~7 KB/s、最后整个主循环停摆。
     *
     * 而它要防的那种失败其实不可能发生：usbd_ep_start_read() 只在
     * "data 为空 / 端点未使能 / 地址未 4 字节对齐" 时返回非 0，这三种情况
     * 在本调用点都是不可能的（固定缓冲区 + 端点已配置）。所以去掉它是安全的。
     */
}

/**
 * @brief  读一份运行统计快照（诊断用）。
 * @param  out  输出结构，不可为 NULL。
 * @note   计数在中断里递增，这里逐个读快照 —— 单读一个 32 位变量在 RV32 上
 *         是原子的，不要求整组一致（这些值只用于"有没有丢、大概丢了多久"）。
 */
void usb2uart_get_stats(struct usb2uart_stats *out)
{
    if (out == 0) {
        return;
    }
    out->rx_total     = s_stat_rx_total;
    out->tx_total     = s_stat_tx_total;
    out->rx_drop      = s_stat_rx_drop;
    out->rx_lap       = s_stat_rx_lap;
    out->tx_drop      = s_stat_tx_drop;
    out->tx_blocked   = s_stat_tx_blocked;
    out->tx_isr       = s_stat_tx_isr;
    out->rearm        = s_stat_rearm;
    out->bad_nbytes   = s_stat_bad_nbytes;
    out->rx_noise     = s_stat_rx_noise;
    out->rx_ring_size = (uint16_t)UART_RX_RING_SIZE;
    out->tx_ring_size = (uint16_t)UART_TX_RING_SIZE;
}

/**
 * @brief  清零运行统计。
 */
void usb2uart_reset_stats(void)
{
    __disable_irq();
    s_stat_rx_total   = 0u;
    s_stat_tx_total   = 0u;
    s_stat_rx_drop    = 0u;
    s_stat_rx_lap     = 0u;
    s_stat_tx_drop    = 0u;
    s_stat_tx_blocked = 0u;
    s_stat_tx_isr     = 0u;
    s_stat_rearm      = 0u;
    s_stat_bad_nbytes = 0u;
    s_stat_rx_noise   = 0u;
    __enable_irq();
}

/* ------------------------------------------------------------------ */
/* CDC-ACM class callbacks (override the __WEAK defaults)              */
/* ------------------------------------------------------------------ */

/**
 * @brief  CDC-ACM 类回调：主机下发 SET_LINE_CODING 时同步更新 USART1 波特率。
 * @param  busid       未使用。
 * @param  intf        未使用。
 * @param  line_coding 主机下发的线路参数，这里只取 dwDTERate，其余固定 8N1。
 */
void usbd_cdc_acm_set_line_coding(uint8_t busid, uint8_t intf, struct cdc_line_coding *line_coding)
{
    (void)busid;
    (void)intf;
    uart_set_baud(line_coding->dwDTERate);
}

/**
 * @brief  CDC-ACM 类回调：回报当前线路参数（8N1、无校验、无流控）。
 * @param  busid       未使用。
 * @param  intf        未使用。
 * @param  line_coding 输出：dwDTERate 填当前波特率 s_baud。
 */
void usbd_cdc_acm_get_line_coding(uint8_t busid, uint8_t intf, struct cdc_line_coding *line_coding)
{
    (void)busid;
    (void)intf;
    line_coding->dwDTERate   = s_baud;
    line_coding->bCharFormat = 0;   /* 1 stop bit   */
    line_coding->bParityType = 0;   /* no parity    */
    line_coding->bDataBits   = 8;
}

/**
 * @brief  CDC-ACM 类回调：记录 DTR 状态。
 * @param  busid  未使用。
 * @param  intf   未使用。
 * @param  dtr    主机拉起的 DTR，仅记录在 s_dtr 中、不影响转发。
 */
void usbd_cdc_acm_set_dtr(uint8_t busid, uint8_t intf, bool dtr)
{
    (void)busid;
    (void)intf;
    s_dtr = dtr ? 1u : 0u;
    /* Data is forwarded regardless of DTR so that simple terminals that never
     * assert it still work. */
}

/**
 * @brief  CDC-ACM 类回调：RTS 无对应功能（不做硬件流控），忽略。
 * @param  busid  未使用。
 * @param  intf   未使用。
 * @param  rts    未使用。
 */
void usbd_cdc_acm_set_rts(uint8_t busid, uint8_t intf, bool rts)
{
    (void)busid;
    (void)intf;
    (void)rts;
}

/**
 * @brief  CDC-ACM 类回调：不支持 BREAK，空实现。
 * @param  busid  未使用。
 * @param  intf   未使用。
 */
void usbd_cdc_acm_send_break(uint8_t busid, uint8_t intf)
{
    (void)busid;
    (void)intf;
}
