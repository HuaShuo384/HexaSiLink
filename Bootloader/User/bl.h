/**
 * @file    bl.h
 * @brief   Bootloader 的固定地址、镜像头格式与服务模式配置。
 *
 * 地址规划（128 KB 单 bank）：
 *
 *   0x00000000 - 0x00003FFF  Bootloader（16 KB，链接脚本 BlLink.ld 卡死上限）
 *   0x00004000 - 0x000040FF  镜像头（256 B，恰好 1 页）
 *   0x00004100 - 0x0001FFFF  应用（0x1BF00 B）
 *
 * 应用链接地址必须是 Ld/Link.ld 里的 0x4100；启动文件会把 mtvec 重新指向
 * 应用自己的向量表，所以 0x4100 上跑中断没有问题。
 */

#ifndef __BL_H__
#define __BL_H__

#include <stdint.h>

#define BL_BOOT_SIZE            0x00004000u
#define BL_APP_HEADER_ADDR      0x00004000u
#define BL_APP_START_ADDR       0x00004100u
#define BL_APP_MAX_SIZE         0x0001BF00u

/** @brief 镜像头 magic，按小端存放为 'H' 'S' 'D' 'F' */
#define BL_IMG_MAGIC            0x46445348u
#define BL_IMG_HDR_VER          1u

/** @brief BKP_DR1 魔术字：应用请求"下次复位进 DFU" */
#define BL_BKP_MAGIC            0x0721u

/** @brief TDI / PC3 上电对地短接检测（见 main.c: strap_low） */
#define BL_STRAP_PORT           GPIOC
#define BL_STRAP_BIT            3u

/** @brief USBHS CONTROL 寄存器（偏移 0x0）。不走 SPL 的 ch32v30x_usb.h：
 *  该头与 CherryUSB 的 usb_def.h 都会定义 USB_PID_* 宏，同一编译单元里会告警。 */
#define BL_USB_CTRL_REG         (*(volatile uint32_t *)0x40023400u)
#define BL_USB_DEV_PU_EN        0x10u

/** @brief INFO.TXT 里的固定信息 */
#define BL_VER_STR              "1.0.0"
#define BL_HW_VER_STR           "v1.0"

/** @brief 镜像头，256 B 页，字段偏移与 tools/make_dfu_image.py 一一对应 */
typedef struct {
    uint32_t magic;             /* 0x00 'HSDF'                       */
    uint16_t hdr_ver;           /* 0x04                              */
    uint16_t rsv;               /* 0x06                              */
    uint32_t img_len;           /* 0x08 应用字节数（0x4100 起）      */
    uint32_t img_crc;           /* 0x0C CRC32 over img_len bytes     */
    char     fw_ver[8];         /* 0x10                              */
    char     build_time[20];    /* 0x18                              */
    char     desc[24];          /* 0x2C                              */
    char     hw_ver[8];         /* 0x44                              */
    char     hw_time[20];       /* 0x4C                              */
} __attribute__((packed)) bl_header_t;

#endif /* __BL_H__ */
