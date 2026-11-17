/**
 * @file    usb_msc.c
 * @brief   Bootloader 的 USB 设备：单 MSC 接口（U 盘）+ HS 描述符。
 *
 * VID 不变，PID 用 0x0205（应用是 0x0204）：换 PID 是为了让 Windows 把它
 * 当成新设备实例，从而绑定 USB 大容量存储驱动，而不是沿用应用那套 WinUSB
 * 的高速缓存关联。BL 不声明 MS OS 2.0 描述符。
 */

#include "usbd_core.h"
#include "usbd_msc.h"
#include "vfat.h"
#include "bl.h"
#include "ch32v30x.h"
#include "ch32v30x_rcc.h"

#define MSC_IN_EP               0x81
#define MSC_OUT_EP              0x02

#define USBD_VID                0x0D28
#define USBD_PID                0x0205
#define USBD_MAX_POWER          250
#define USBD_LANGID_STRING      1033

#define USB_HS_BULK_MPS         512
#define USB_FS_BULK_MPS         64

#define USB_CONFIG_SIZE         (9 + MSC_DESCRIPTOR_LEN)

static const uint8_t device_descriptor[] = {
    USB_DEVICE_DESCRIPTOR_INIT(USB_2_0, 0x00, 0x00, 0x00,
                               USBD_VID, USBD_PID, 0x0100, 0x01),
};

static const uint8_t config_descriptor_hs[] = {
    USB_CONFIG_DESCRIPTOR_INIT(USB_CONFIG_SIZE, 1, 0x01,
                               USB_CONFIG_BUS_POWERED, USBD_MAX_POWER),
    MSC_DESCRIPTOR_INIT(0x00, MSC_OUT_EP, MSC_IN_EP, USB_HS_BULK_MPS, 0x00),
};

static const uint8_t config_descriptor_fs[] = {
    USB_CONFIG_DESCRIPTOR_INIT(USB_CONFIG_SIZE, 1, 0x01,
                               USB_CONFIG_BUS_POWERED, USBD_MAX_POWER),
    MSC_DESCRIPTOR_INIT(0x00, MSC_OUT_EP, MSC_IN_EP, USB_FS_BULK_MPS, 0x00),
};

static const uint8_t device_quality_descriptor[] = {
    USB_DEVICE_QUALIFIER_DESCRIPTOR_INIT(USB_2_0, 0x00, 0x00, 0x00, 0x01),
};

/* UID -> 24 位十六进制序列号，免得同一台 PC 上多个探针撞名 */
static char s_serial[25];

static const char *string_descriptors[] = {
    (const char[]){ 0x09, 0x04 },     /* 0: en-US            */
    "HexaSilicon",                    /* 1: iManufacturer    */
    "HexaSiLink DFU",                 /* 2: iProduct         */
};

static const uint8_t *device_descriptor_callback(uint8_t speed)
{
    (void)speed;
    return device_descriptor;
}

static const uint8_t *config_descriptor_callback(uint8_t speed)
{
    return (speed == USB_SPEED_HIGH) ? config_descriptor_hs : config_descriptor_fs;
}

static const uint8_t *device_quality_descriptor_callback(uint8_t speed)
{
    (void)speed;
    return device_quality_descriptor;
}

static const uint8_t *other_speed_config_descriptor_callback(uint8_t speed)
{
    (void)speed;
    return config_descriptor_fs;
}

static const char *string_descriptor_callback(uint8_t speed, uint8_t index)
{
    (void)speed;
    if (index == 3u) {
        return s_serial;
    }
    if (index >= (sizeof(string_descriptors) / sizeof(char *))) {
        return NULL;
    }
    return string_descriptors[index];
}

static const struct usb_descriptor msc_descriptor = {
    .device_descriptor_callback         = device_descriptor_callback,
    .config_descriptor_callback         = config_descriptor_callback,
    .device_quality_descriptor_callback = device_quality_descriptor_callback,
    .other_speed_descriptor_callback    = other_speed_config_descriptor_callback,
    .string_descriptor_callback         = string_descriptor_callback,
};

static void usbd_event_handler(uint8_t busid, uint8_t event)
{
    (void)busid;
    (void)event;
}

/* ------------------------------------------------------------------ */
/* CherryUSB 端口钩子                                                  */
/* ------------------------------------------------------------------ */

void usb_dc_low_level_init(void)
{
    /* HSE 12 MHz -> 4 MHz 参考 -> 480 MHz PHY，核心时钟分频 3（与应用一致） */
    RCC_USBCLK48MConfig(RCC_USBCLK48MCLKSource_USBPHY);
    RCC_USBHSPLLCLKConfig(RCC_HSBHSPLLCLKSource_HSE);
    RCC_USBHSConfig(RCC_USBPLL_Div3);
    RCC_USBHSPLLCKREFCLKConfig(RCC_USBHSPLLCKREFCLK_4M);
    RCC_USBHSPHYPLLALIVEcmd(ENABLE);

    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_USBHS, ENABLE);
    NVIC_EnableIRQ(USBHS_IRQn);
}

/* ------------------------------------------------------------------ */
/* MSC 回调（覆盖 usbd_msc.c 里的 __WEAK 默认实现）                    */
/* ------------------------------------------------------------------ */

void usbd_msc_get_cap(uint8_t busid, uint8_t lun, uint32_t *block_num, uint32_t *block_size)
{
    (void)busid;
    (void)lun;
    *block_num = VFAT_SECTOR_COUNT;
    *block_size = VFAT_SECTOR_SIZE;
}

int usbd_msc_sector_read(uint8_t busid, uint8_t lun, uint32_t sector, uint8_t *buffer, uint32_t length)
{
    (void)busid;
    (void)lun;
    vfat_read(sector, buffer, length);
    return 0;
}

int usbd_msc_sector_write(uint8_t busid, uint8_t lun, uint32_t sector, uint8_t *buffer, uint32_t length)
{
    (void)busid;
    (void)lun;
    vfat_write(sector, buffer, length);
    return 0;
}

/* ------------------------------------------------------------------ */

static struct usbd_interface s_msc_intf;


void usb_msc_init(void)
{
    static const char hx[] = "0123456789ABCDEF";

    for (uint32_t i = 0; i < 3u; i++) {
        uint32_t uid = *(const uint32_t *)(0x1FFFF7E8u + i * 4u);
        for (uint32_t n = 0; n < 8u; n++) {
            s_serial[i * 8u + n] = hx[(uid >> (n * 4u)) & 0xFu];
        }
    }
    s_serial[24] = '\0';

    usbd_desc_register(0, &msc_descriptor);
    usbd_add_interface(0, usbd_msc_init_intf(0, &s_msc_intf, MSC_OUT_EP, MSC_IN_EP));
    usbd_initialize(0, USBHS_BASE, usbd_event_handler);
}
