/**
 * @file    usb_config.h
 * @brief   Bootloader 的 CherryUSB 配置：只有一路 MSC，高速，bare metal。
 *
 * MSC 用 POLLING 模式：2 KB 块的擦写放在主循环里做（约几 ms），
 * 不占用 USB 中断，也不依赖 RTOS。
 */

#ifndef CHERRYUSB_CONFIG_H
#define CHERRYUSB_CONFIG_H

/* 日志整体编译掉，省 flash */
#define CONFIG_USB_PRINTF(...)
#define CONFIG_USB_DBG_LEVEL (-1)

#define CONFIG_USB_ALIGN_SIZE 4

/* CH32V30x 没有数据 cache */
#define USB_NOCACHE_RAM_SECTION

#ifndef CONFIG_USBDEV_MAX_BUS
#define CONFIG_USBDEV_MAX_BUS 1
#endif

#define CONFIG_USBDEV_REQUEST_BUFFER_LEN 512

/* 480 Mbps */
#define CONFIG_USB_HS

/* ---- MSC ---- */
#define CONFIG_USBDEV_MSC_MAX_LUN 1
/* 逻辑扇区 2048 B，这里必须与 vfat.c 的 SEC_SZ 一致 */
#define CONFIG_USBDEV_MSC_MAX_BUFSIZE 2048
#define CONFIG_USBDEV_MSC_POLLING

/* SCSI INQUIRY 字段上限 8 / 16 / 4 字节 */
#define CONFIG_USBDEV_MSC_MANUFACTURER_STRING "HexaSil"
#define CONFIG_USBDEV_MSC_PRODUCT_STRING      "HexaSiLink DFU"
#define CONFIG_USBDEV_MSC_VERSION_STRING      "1.0"

#endif /* CHERRYUSB_CONFIG_H */
