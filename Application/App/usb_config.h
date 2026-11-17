/**
 * @file    usb_config.h
 * @brief   CherryUSB 配置头：本工程只覆盖少数选项，正文其余宏照抄上游模板默认值，不再逐个注释。
 *
 * CherryUSB configuration for the CH32V305 high speed DAPLink
 *
 * Bare metal: no OSAL is required because CONFIG_USBDEV_EP0_THREAD is not
 * defined, so EP0 is processed directly from the USBHS interrupt.
 *
 * @note    本工程实际关心 / 改动过的项：
 *          - CONFIG_USB_DBG_LEVEL = -1：日志整体编译掉，省下约 0.5 KB flash
 *          - CONFIG_USB_HS：使用 CH32 USBHS 控制器的高速模式（480 Mbps）
 *          - CONFIG_USBDEV_ADVANCE_DESC 未定义：字符串描述符由 App/dap_main.c 的回调提供
 *          - USB_NOCACHE_RAM_SECTION 为空：CH32V30x 没有数据 cache，DMA 直接看 RAM
 *          - CONFIG_USBDEV_REQUEST_BUFFER_LEN = 512：兼容高速批量传输的最大包长
 */

#ifndef CHERRYUSB_CONFIG_H
#define CHERRYUSB_CONFIG_H

/* NOTE: do *not* include "ch32v30x.h" here.
 * usb_dc_usbhs.c includes both this file (through usbd_core.h) and its own
 * usb_ch32_usbhs_reg.h, and both declare USBHSD_TypeDef / USBHSH_TypeDef.
 * Keeping the SPL header out of the CherryUSB translation units avoids the
 * redefinition. */

/* ---------------- common ---------------- */

/* CherryUSB logging is compiled out completely.
 *
 * This used to be `printf` at USB_DBG_ERROR level, which was enough to pull
 * newlib's entire printf family (_vfprintf_r, _write, malloc via _sbrk_r, ...)
 * into the image for a handful of error strings on a device that has no
 * console.  Dropping it saves about 0.5 KB of flash on every build.
 *
 * usb_log.h has no "none" level -- USB_DBG_ERROR is 0 and the guards are
 * `#if (CONFIG_USB_DBG_LEVEL >= USB_DBG_ERROR)`, so -1 is what disables them
 * all.  USB_ASSERT still traps (its `while (1) {}` is outside the log macro);
 * it just stays silent.
 *
 * Set this back to USB_DBG_ERROR and give CONFIG_USB_PRINTF a real backend if
 * CherryUSB logging is ever needed again. */
#define CONFIG_USB_PRINTF(...)
#define CONFIG_USB_DBG_LEVEL (-1)

#define CONFIG_USB_ALIGN_SIZE 4

/* CH32V30x has no data cache; DMA sees RAM directly. */
#define USB_NOCACHE_RAM_SECTION

/* ---------------- device ---------------- */

#ifndef CONFIG_USBDEV_MAX_BUS
#define CONFIG_USBDEV_MAX_BUS 1
#endif

#define CONFIG_USBDEV_REQUEST_BUFFER_LEN 512

/* High speed (480 Mbps) operation of the CH32 USBHS controller. */
#define CONFIG_USB_HS

/* String descriptors are produced by the callback in App/dap_main.c. */
/* #define CONFIG_USBDEV_ADVANCE_DESC */

/* ---------------- port ---------------- */

/* usb_dc_usbhs.c talks to USBHSD via its own register map. */

#endif /* CHERRYUSB_CONFIG_H */
