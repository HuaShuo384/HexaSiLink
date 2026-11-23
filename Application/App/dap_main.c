/**
 * @file    dap_main.c
 * @brief   CMSIS-DAP v2（WinUSB bulk）的 USB 胶水层：设备描述符、端点收发队列与 DAP 命令主循环。
 *
 * CMSIS-DAP v2 (WinUSB bulk) USB glue for CH32V305GBU6
 *
 * One vendor interface, two bulk endpoints, MS OS 2.0 descriptors so that
 * Windows binds WinUSB automatically (no Zadig needed).
 *
 *   EP 0x02 OUT  host -> device   (DAP commands)
 *   EP 0x81 IN   device -> host   (DAP responses)
 *
 * Derived from CherryDAP (projects/hpm5301evklite) with the CDC/HID/MSC/WebUSB
 * parts removed for the SWD-only v1 image.
 *
 * @note    本文件同时注册 CDC-ACM（USB2UART）功能：配置描述符里接口 0 是
 *          CMSIS-DAP v2，接口 1/2 是 CDC-ACM；两种功能共用 usbd_event_handler()。
 */

#include <string.h>
#include "usbd_core.h"
#include "usbd_cdc_acm.h"
/* DAP_config.h must precede DAP.h: DAP.h relies on __STATIC_FORCEINLINE and
 * the pin macros coming from the configuration header (same order as DAP.c). */
#include "DAP_config.h"
#include "DAP.h"
#include "board.h"
#include "led.h"
#include "usb2uart.h"
#include "debug.h"
#include "ch32v30x_bkp.h"
#include "ch32v30x_pwr.h"
#include "ch32v30x_rcc.h"

/* ------------------------------------------------------------------ */
/* Identity                                                            */
/* ------------------------------------------------------------------ */

/** @name 设备标识：必须用 DAPLink 的 VID/PID，主机工具只认硬编码列表 @{ */
/* ARM mbed DAPLink USB IDs.
 *
 * Almost every host tool identifies a CMSIS-DAP probe by a hard coded VID/PID
 * list rather than by probing the interface:
 *   - pyOCD keeps CMSIS_DAP_VIDPIDS ("update list of known CMSIS-DAP probes")
 *     and reports "No available debug probes are connected" for anything else
 *   - Keil MDK and OpenOCD filter the same way
 * So a DAPLink clone MUST use the DAPLink IDs, otherwise the device enumerates
 * perfectly and no tool will ever list it.
 *
 * Do not "brand" this with the WCH VID: 0x1A86 is WCH's USB-serial VID, and
 * 0x8012 is the WCH-LinkE product ID, so it is neither recognised as a DAPLink
 * nor free of collisions.  0x0D28/0x0204 is what CherryDAP and DAPLink use. */
#define USBD_VID            0x0D28
#define USBD_PID            0x0204
#define USBD_MAX_POWER      500          /* mA */
#define USBD_LANGID_STRING  1033         /* en-US */
/** @} */

/** @name CMSIS-DAP v2 批量端点（接口 0） @{ */
#define DAP_IN_EP           0x81
#define DAP_OUT_EP          0x02
/** @} */

#define USBD_WINUSB_VENDOR_CODE 0x20

/* CH32V30x USBHS base (0x40000000 + 0x23400).  The CherryUSB ch32hs port
 * addresses the controller through its own register map, this value is only
 * carried for API symmetry. */
#define DAP_USB_BASE        0x40023400UL

/* ------------------------------------------------------------------ */
/* MS OS 2.0 / WinUSB                                                  */
/* ------------------------------------------------------------------ */

/** @name MS OS 2.0 描述符各段长度 @{ */
#define WINUSB_DESCRIPTOR_SET_HEADER_SIZE  10
#define WINUSB_FUNCTION_SUBSET_HEADER_SIZE 8
#define WINUSB_FEATURE_COMPATIBLE_ID_SIZE  20
#define FUNCTION_SUBSET_LEN                160
#define DEVICE_INTERFACE_GUIDS_FEATURE_LEN 132
/** @} */

#define USBD_WINUSB_DESC_SET_LEN \
    (WINUSB_DESCRIPTOR_SET_HEADER_SIZE + FUNCTION_SUBSET_LEN)

#define USBD_NUM_DEV_CAPABILITIES 1
#define USBD_WINUSB_DESC_LEN      28
#define USBD_BOS_WTOTALLENGTH     (0x05 + USBD_WINUSB_DESC_LEN)

static const uint8_t USBD_WinUSBDescriptorSetDescriptor[] = {
    WBVAL(WINUSB_DESCRIPTOR_SET_HEADER_SIZE), /* wLength              */
    WBVAL(WINUSB_SET_HEADER_DESCRIPTOR_TYPE), /* wDescriptorType      */
    0x00, 0x00, 0x03, 0x06,                   /* dwWindowsVersion >= 8.1 */
    WBVAL(USBD_WINUSB_DESC_SET_LEN),          /* wDescriptorSetTotalLength */

    /* Function subset */
    WBVAL(WINUSB_FUNCTION_SUBSET_HEADER_SIZE), /* wLength          */
    WBVAL(WINUSB_SUBSET_HEADER_FUNCTION_TYPE), /* wDescriptorType  */
    0x00,                                      /* bFirstInterface   */
    0x00,                                      /* bReserved        */
    WBVAL(FUNCTION_SUBSET_LEN),                /* wSubsetLength    */

    /* Compatible ID */
    WBVAL(WINUSB_FEATURE_COMPATIBLE_ID_SIZE),  /* wLength          */
    WBVAL(WINUSB_FEATURE_COMPATIBLE_ID_TYPE),  /* wDescriptorType  */
    'W', 'I', 'N', 'U', 'S', 'B', 0, 0,        /* CompatibleId     */
    0, 0, 0, 0, 0, 0, 0, 0,                    /* SubCompatibleId  */

    /* Device interface GUID property */
    WBVAL(DEVICE_INTERFACE_GUIDS_FEATURE_LEN), /* wLength          */
    WBVAL(WINUSB_FEATURE_REG_PROPERTY_TYPE),   /* wDescriptorType  */
    WBVAL(WINUSB_PROP_DATA_TYPE_REG_MULTI_SZ), /* wPropertyDataType*/
    WBVAL(42),                                 /* wPropertyNameLength */
    'D', 0, 'e', 0, 'v', 0, 'i', 0, 'c', 0, 'e', 0,
    'I', 0, 'n', 0, 't', 0, 'e', 0, 'r', 0, 'f', 0, 'a', 0, 'c', 0, 'e', 0,
    'G', 0, 'U', 0, 'I', 0, 'D', 0, 's', 0, 0, 0,
    WBVAL(80),                                 /* wPropertyDataLength */
    '{', 0,
    'C', 0, 'D', 0, 'B', 0, '3', 0, 'B', 0, '5', 0, 'A', 0, 'D', 0, '-', 0,
    '2', 0, '9', 0, '3', 0, 'B', 0, '-', 0,
    '4', 0, '6', 0, '6', 0, '3', 0, '-', 0,
    'A', 0, 'A', 0, '3', 0, '6', 0, '-',
    0, '1', 0, 'A', 0, 'A', 0, 'E', 0, '4', 0, '6', 0, '4', 0, '6', 0, '3', 0, '7', 0, '7', 0, '6', 0,
    '}', 0, 0, 0, 0, 0
};

static const uint8_t USBD_BinaryObjectStoreDescriptor[] = {
    0x05,                         /* bLength            */
    0x0f,                         /* bDescriptorType    */
    WBVAL(USBD_BOS_WTOTALLENGTH), /* wTotalLength       */
    USBD_NUM_DEV_CAPABILITIES,    /* bNumDeviceCaps     */
    USBD_WINUSB_DESC_LEN,         /* bLength            */
    0x10,                         /* bDescriptorType    */
    USB_DEVICE_CAPABILITY_PLATFORM,
    0x00,                         /* bReserved          */
    0xDF, 0x60, 0xDD, 0xD8,       /* PlatformCapabilityUUID (MS OS 2.0) */
    0x89, 0x45, 0xC7, 0x4C,
    0x9C, 0xD2, 0x65, 0x9D,
    0x9E, 0x64, 0x8A, 0x9F,
    0x00, 0x00, 0x03, 0x06,       /* dwWindowsVersion >= 8.1 */
    WBVAL(USBD_WINUSB_DESC_SET_LEN),
    USBD_WINUSB_VENDOR_CODE,
    0x00,                         /* bAltEnumCode       */
};

/* ------------------------------------------------------------------ */
/* Descriptors                                                         */
/* ------------------------------------------------------------------ */

#define CMSIS_DAP_INTERFACE_SIZE (9 + 7 + 7)
/* Interface 0 (CMSIS-DAP v2 / WinUSB) + interface 1,2 (CDC-ACM -> USART1).
 * CDC_ACM_DESCRIPTOR_INIT emits the IAD plus both CDC interfaces. */
#define USB_CONFIG_SIZE          (9 + CMSIS_DAP_INTERFACE_SIZE + CDC_ACM_DESCRIPTOR_LEN)
#define INTF_NUM                 3

#define USB_HS_BULK_MPS  512
#define USB_FS_BULK_MPS  64

static const uint8_t device_descriptor[] = {
    /* Multi-function composite device: the CDC function carries an IAD, and
     * the USB 2.0 IAD ECN requires the multi-interface function signature
     * 0xEF/0x02/0x01 whenever IADs are present.  WinUSB for interface 0 comes
     * from the MS OS 2.0 descriptor set, not from this class code.
     * (pyOCD's filter_device_by_class() accepts both 0x00 and 0xEF.) */
    USB_DEVICE_DESCRIPTOR_INIT(USB_2_1, 0xEF, 0x02, 0x01,
                               USBD_VID, USBD_PID, 0x0100, 0x01),
};

/* Configuration used while running at High Speed. */
static const uint8_t config_descriptor_hs[] = {
    USB_CONFIG_DESCRIPTOR_INIT(USB_CONFIG_SIZE, INTF_NUM, 0x01,
                               USB_CONFIG_BUS_POWERED, USBD_MAX_POWER),
    /* Interface 0: CMSIS-DAP v2 vendor interface -> WinUSB via MS OS 2.0 */
    USB_INTERFACE_DESCRIPTOR_INIT(0x00, 0x00, 0x02, 0xFF, 0x00, 0x00, USB_STRING_INTERFACE_INDEX),
    USB_ENDPOINT_DESCRIPTOR_INIT(DAP_OUT_EP, USB_ENDPOINT_TYPE_BULK, USB_HS_BULK_MPS, 0x00),
    USB_ENDPOINT_DESCRIPTOR_INIT(DAP_IN_EP,  USB_ENDPOINT_TYPE_BULK, USB_HS_BULK_MPS, 0x00),
    /* Interface 1 + 2: CDC-ACM virtual COM port -> USART1 (remapped PB15/PA8) */
    CDC_ACM_DESCRIPTOR_INIT(0x01, USB2UART_CDC_INT_EP, USB2UART_CDC_OUT_EP,
                            USB2UART_CDC_IN_EP, USB_HS_BULK_MPS, USB2UART_STRING_INDEX),
};

/* "Other speed" configuration: what the device would look like at Full Speed. */
static const uint8_t config_descriptor_fs[] = {
    USB_CONFIG_DESCRIPTOR_INIT(USB_CONFIG_SIZE, INTF_NUM, 0x01,
                               USB_CONFIG_BUS_POWERED, USBD_MAX_POWER),
    USB_INTERFACE_DESCRIPTOR_INIT(0x00, 0x00, 0x02, 0xFF, 0x00, 0x00, USB_STRING_INTERFACE_INDEX),
    USB_ENDPOINT_DESCRIPTOR_INIT(DAP_OUT_EP, USB_ENDPOINT_TYPE_BULK, USB_FS_BULK_MPS, 0x00),
    USB_ENDPOINT_DESCRIPTOR_INIT(DAP_IN_EP,  USB_ENDPOINT_TYPE_BULK, USB_FS_BULK_MPS, 0x00),
    CDC_ACM_DESCRIPTOR_INIT(0x01, USB2UART_CDC_INT_EP, USB2UART_CDC_OUT_EP,
                            USB2UART_CDC_IN_EP, USB_FS_BULK_MPS, USB2UART_STRING_INDEX),
};

static const uint8_t device_quality_descriptor[] = {
    USB_DEVICE_QUALIFIER_DESCRIPTOR_INIT(USB_2_1, 0x00, 0x00, 0x00, 0x01),
};

/* String descriptor table.
 *
 * Index 5 (iInterface) is NOT cosmetic: the CMSIS-DAP specification requires the
 * CMSIS-DAP v2 bulk interface string to contain "CMSIS-DAP", and every host tool
 * enforces it as the very first test when identifying a probe.  pyOCD's
 * _match_cmsis_dap_v2_interface() (pyusb_v2_backend.py) does:
 *
 *     if (interface_name is None) or ("CMSIS-DAP" not in interface_name):
 *         return False
 *
 * so with a product-only string the device enumerates perfectly, answers
 * DAP_Info correctly, and is still invisible to pyOCD / Keil / OpenOCD.
 *
 * The serial number deliberately starts with "0000" and is generated by
 * board_serial(): the first four characters are the generic Mbed board ID,
 * the last four are a 20-bit Base32 hash of the chip UID, so every unit gets
 * a stable, distinct 8-character serial without losing the DAPLink quirk.
 * pyOCD treats a probe
 * whose VID/PID is DAPLink's (0x0D28:0x0204) as DAPLink firmware and reads
 * unique_id[0:4] as an Mbed board ID (cmsis_dap_probe.py).  An all-zero board
 * ID means "generic firmware, not associated with any board", which is exactly
 * right here: it skips the board lookup instead of warning about an unknown
 * board, and it cannot be mistaken for some real board later.  Picking a real
 * Mbed board ID would be worse than cosmetic -- board_info.target feeds pyOCD's
 * default target selection, so the probe would try to connect as that board.
 *
 * Every string is limited to 126 ASCII characters: CherryUSB builds the
 * descriptor as 2*strlen+2 bytes with a single-byte bLength (usbd_core.c), and
 * it forces the high byte of each UTF-16 unit to zero, so non-ASCII cannot be
 * represented. */
static const char *string_descriptors[] = {
    (const char[]){ 0x09, 0x04 },   /* 0: LANGID (en-US)              */
    "HexaSilicon",                  /* 1: iManufacturer               */
    "HexaSiLink CMSIS-DAP",         /* 2: iProduct                    */
    NULL,                           /* 3: iSerialNumber -> board_serial() */
    "HexaSiLink UART",              /* 4: CDC-ACM iInterface          */
    "HexaSiLink CMSIS-DAP",         /* 5: iInterface  <- required     */
};

/**
 * @brief  返回设备描述符（只有一份，不分速度）。
 * @param  speed  主机协商到的速度，未使用。
 * @return 设备描述符首地址。
 */
static const uint8_t *device_descriptor_callback(uint8_t speed)
{
    (void)speed;
    return device_descriptor;
}

/**
 * @brief  按实际协商到的速度返回对应的配置描述符。
 * @param  speed  USB_SPEED_HIGH 时返回高速配置，否则返回全速配置。
 * @return 高速 / 全速配置描述符首地址。
 *
 * A High-Speed capable device MUST report 64 byte bulk max packet size
 * while it is actually running at Full Speed.  Reporting 512 there is
 * illegal and makes the host reject the configuration, which shows up as
 * "device enumerated but no driver / no tool can open it".
 * Note the CH32HS port's usbd_get_port_speed() always claims HIGH, so the
 * speed reported here is what the controller really negotiated.
 */
static const uint8_t *config_descriptor_callback(uint8_t speed)
{
    if (speed == USB_SPEED_HIGH) {
        return config_descriptor_hs;
    }
    return config_descriptor_fs;
}

/**
 * @brief  返回设备限定符（Device Qualifier）描述符。
 * @param  speed  主机协商到的速度，未使用。
 * @return 设备限定符描述符首地址。
 */
static const uint8_t *device_quality_descriptor_callback(uint8_t speed)
{
    (void)speed;
    return device_quality_descriptor;
}

/**
 * @brief  返回"其他速度"配置描述符，固定使用全速表。
 * @param  speed  主机协商到的速度，未使用。
 * @return 全速配置描述符首地址。
 */
static const uint8_t *other_speed_config_descriptor_callback(uint8_t speed)
{
    (void)speed;
    return config_descriptor_fs;
}

/**
 * @brief  按索引返回字符串描述符。
 * @param  speed  主机协商到的速度，未使用。
 * @param  index  字符串索引，对应 string_descriptors[]。
 * @return 字符串首地址；index 越界时返回 NULL。
 */
static const char *string_descriptor_callback(uint8_t speed, uint8_t index)
{
    (void)speed;
    if (index == 3u) {
        return board_serial();
    }
    if (index >= (sizeof(string_descriptors) / sizeof(char *))) {
        return NULL;
    }
    return string_descriptors[index];
}

static struct usb_msosv2_descriptor msosv2_desc = {
    .vendor_code   = USBD_WINUSB_VENDOR_CODE,
    .compat_id     = USBD_WinUSBDescriptorSetDescriptor,
    .compat_id_len = USBD_WINUSB_DESC_SET_LEN,
};

static struct usb_bos_descriptor bos_desc = {
    .string     = USBD_BinaryObjectStoreDescriptor,
    .string_len = USBD_BOS_WTOTALLENGTH,
};

static const struct usb_descriptor cmsisdap_descriptor = {
    .device_descriptor_callback           = device_descriptor_callback,
    .config_descriptor_callback           = config_descriptor_callback,
    .device_quality_descriptor_callback   = device_quality_descriptor_callback,
    .other_speed_descriptor_callback      = other_speed_config_descriptor_callback,
    .string_descriptor_callback           = string_descriptor_callback,
    .msosv2_descriptor                    = &msosv2_desc,
    .bos_descriptor                       = &bos_desc,
};

/* ------------------------------------------------------------------ */
/* DAP request / response queues                                       */
/* ------------------------------------------------------------------ */

static volatile uint16_t USB_RequestIndexI  = 0;
static volatile uint16_t USB_RequestIndexO  = 0;
static volatile uint16_t USB_RequestCountI  = 0;
static volatile uint16_t USB_RequestCountO  = 0;
static volatile uint8_t  USB_RequestIdle    = 1;

static volatile uint16_t USB_ResponseIndexI = 0;
static volatile uint16_t USB_ResponseIndexO = 0;
static volatile uint16_t USB_ResponseCountI = 0;
static volatile uint16_t USB_ResponseCountO = 0;
static volatile uint8_t  USB_ResponseIdle   = 1;

static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX
    uint8_t USB_Request[DAP_PACKET_COUNT][DAP_PACKET_SIZE];
static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX
    uint8_t USB_Response[DAP_PACKET_COUNT][DAP_PACKET_SIZE];
static uint16_t USB_RespSize[DAP_PACKET_COUNT];

/**
 * @brief  取 DAP OUT 端点实际协商出的最大包长，作为一次 OUT 读取的长度。
 * @return 端点 MPS；取不到时退回 DAP_PACKET_SIZE。
 *
 * A CMSIS-DAP command is at most one USB packet.  Post the OUT read with the
 * endpoint's real max packet size so the transfer completes as soon as the host
 * sends a packet.  With a hard coded 512 while the device runs at Full Speed
 * (MPS 64) the CH32HS port would keep waiting for more data and never report
 * the transfer as complete, so no command would ever be dispatched.
 */
static uint32_t dap_out_read_len(void)
{
    uint16_t mps = usbd_get_ep_mps(0, DAP_OUT_EP);
    return mps ? (uint32_t)mps : DAP_PACKET_SIZE;
}

/**
 * @brief  CherryUSB 设备事件回调：复位时清空收发队列，配置完成后挂上第一个 OUT 读。
 * @param  busid  USB 总线号，未使用（本工程只有一条总线）。
 * @param  event  USBD_EVENT_RESET / USBD_EVENT_CONFIGURED / USBD_EVENT_DISCONNECTED。
 */
static void usbd_event_handler(uint8_t busid, uint8_t event)
{
    (void)busid;
    switch (event) {
        case USBD_EVENT_RESET:
            USB_RequestIndexI = 0;
            USB_RequestIndexO = 0;
            USB_RequestCountI = 0;
            USB_RequestCountO = 0;
            USB_RequestIdle   = 1;
            USB_ResponseIndexI = 0;
            USB_ResponseIndexO = 0;
            USB_ResponseCountI = 0;
            USB_ResponseCountO = 0;
            USB_ResponseIdle   = 1;
            led_usb_down();
            break;

        case USBD_EVENT_CONFIGURED:
            USB_RequestIdle = 0;
            usbd_ep_start_read(0, DAP_OUT_EP, USB_Request[0], dap_out_read_len());
            usb2uart_usb_configured();
            led_usb_configured();
            break;

        case USBD_EVENT_DISCONNECTED:
            led_usb_down();
            break;

        default:
            break;
    }
}

/**
 * @brief  判断该 DAP 命令是否真的在搬数据，用于驱动 ACT 指示灯。
 * @param  cmd  DAP 命令 ID，即 USB_Request[][0]。
 * @return 1 = 会驱动 SWD/JTAG 时序或访问目标内存；0 = 纯管理类命令。
 *
 * Which DAP commands count as "the link moved something".
 *
 * Deliberately excludes DAP_Info / DAP_Connect / DAP_Disconnect / DAP_Delay
 * and similar housekeeping: tools poll DAP_Info regularly and it would make
 * ACT blink while nothing is actually being transferred.  Everything here
 * either clocks the SDW/JTAG lines or touches target memory.
 */
static uint32_t dap_cmd_moves_data(uint8_t cmd)
{
    switch (cmd) {
        case ID_DAP_Transfer:
        case ID_DAP_TransferBlock:
        case ID_DAP_WriteABORT:
        case ID_DAP_SWJ_Sequence:
        case ID_DAP_SWD_Sequence:
        case ID_DAP_JTAG_Sequence:
        case ID_DAP_SWJ_Pins:
        case ID_DAP_ResetTarget:
        case ID_DAP_ExecuteCommands:    /* coalesced batch, normally transfers */
            return 1u;
        default:
            return 0u;
    }
}

/**
 * @brief  DAP OUT 端点收到命令：命令入队，队列还有空间时提前挂上下一次 OUT 读。
 * @param  busid  未使用。
 * @param  ep     未使用。
 * @param  nbytes 未使用（命令长度由命令自身解析）。
 * @note   ID_DAP_TransferAbort 不占队列槽位，只置 DAP_TransferAbort 标志。
 */
static void dap_out_callback(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    (void)busid;
    (void)ep;
    (void)nbytes;

    if (USB_Request[USB_RequestIndexI][0] == ID_DAP_TransferAbort) {
        DAP_TransferAbort = 1U;
    } else {
        USB_RequestIndexI++;
        if (USB_RequestIndexI == DAP_PACKET_COUNT) {
            USB_RequestIndexI = 0U;
        }
        USB_RequestCountI++;
    }

    /* Queue the next OUT transfer while there is room. */
    if ((uint16_t)(USB_RequestCountI - USB_RequestCountO) != DAP_PACKET_COUNT) {
        usbd_ep_start_read(0, DAP_OUT_EP, USB_Request[USB_RequestIndexI], dap_out_read_len());
    } else {
        USB_RequestIdle = 1U;
    }
}

/**
 * @brief  DAP IN 端点发送完成：响应队列里还有数据就继续发，否则置为空闲。
 * @param  busid  未使用。
 * @param  ep     未使用。
 * @param  nbytes 未使用。
 */
static void dap_in_callback(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    (void)busid;
    (void)ep;
    (void)nbytes;

    if (USB_ResponseCountI != USB_ResponseCountO) {
        usbd_ep_start_write(0, DAP_IN_EP, USB_Response[USB_ResponseIndexO],
                            USB_RespSize[USB_ResponseIndexO]);
        USB_ResponseIndexO++;
        if (USB_ResponseIndexO == DAP_PACKET_COUNT) {
            USB_ResponseIndexO = 0U;
        }
        USB_ResponseCountO++;
    } else {
        USB_ResponseIdle = 1U;
    }
}

static struct usbd_endpoint dap_out_ep = {
    .ep_addr = DAP_OUT_EP,
    .ep_cb   = dap_out_callback,
};

static struct usbd_endpoint dap_in_ep = {
    .ep_addr = DAP_IN_EP,
    .ep_cb   = dap_in_callback,
};

static struct usbd_interface dap_intf;

/* --- USB2UART (CDC-ACM) : interface 1 = comm, interface 2 = data --- */
static struct usbd_endpoint cdc_out_ep = {
    .ep_addr = USB2UART_CDC_OUT_EP,
    .ep_cb   = usb2uart_cdc_out_cb,
};

static struct usbd_endpoint cdc_in_ep = {
    .ep_addr = USB2UART_CDC_IN_EP,
    .ep_cb   = usb2uart_cdc_in_cb,
};

static struct usbd_interface cdc_intf_comm;
static struct usbd_interface cdc_intf_data;

/* ------------------------------------------------------------------ */
/* Public API                                                          */
/* ------------------------------------------------------------------ */

/**
 * @brief  DAP 初始化：初始化 DAP 与 SWD 引脚，注册描述符、接口和端点，最后启动 USB 设备。
 * @note   CDC-ACM（USB2UART）的两个接口也在这里注册；应在 USB 中断使能前调用。
 */
void chry_dap_init(void)
{
    DAP_Setup();
    PORT_SWD_SETUP();

    usbd_desc_register(0, &cmsisdap_descriptor);

    usbd_add_interface(0, &dap_intf);
    usbd_add_endpoint(0, &dap_out_ep);
    usbd_add_endpoint(0, &dap_in_ep);

    /* CDC-ACM: the class handler is registered on both interfaces, the
     * endpoints carry the bulk traffic. */
    usbd_add_interface(0, usbd_cdc_acm_init_intf(0, &cdc_intf_comm));
    usbd_add_interface(0, usbd_cdc_acm_init_intf(0, &cdc_intf_data));
    usbd_add_endpoint(0, &cdc_out_ep);
    usbd_add_endpoint(0, &cdc_in_ep);

    usbd_initialize(0, DAP_USB_BASE, usbd_event_handler);
}

/**
 * @brief  DAP 命令主循环：取出 OUT 队列中的命令执行，并把响应挂到 IN 队列发送。
 * @note   本函数会就地合并连续到达的 ID_DAP_QueueCommands（改写成 ID_DAP_ExecuteCommands），
 *         即改写 USB_Request[] 缓冲区内容，而非 USB 线上的数据。
 */
void chry_dap_handle(void)
{
    uint32_t n;

    /* DAP_vendor.c 的 0x82 ENTER_DFU 只置标志，这里等响应发完再复位。 */
    extern volatile uint8_t g_dap_enter_dfu;
    if (g_dap_enter_dfu) {
        Delay_Ms(50);
        RCC_APB1PeriphClockCmd(RCC_APB1Periph_PWR | RCC_APB1Periph_BKP, ENABLE);
        PWR_BackupAccessCmd(ENABLE);
        BKP_WriteBackupRegister(BKP_DR1, 0x0721);
        NVIC_SystemReset();
    }

    while (USB_RequestCountI != USB_RequestCountO) {
        n = USB_RequestIndexO;

        /* Coalesce queued commands. */
        while (USB_Request[n][0] == ID_DAP_QueueCommands) {
            USB_Request[n][0] = ID_DAP_ExecuteCommands;
            n++;
            if (n == DAP_PACKET_COUNT) {
                n = 0U;
            }
            if (n == USB_RequestIndexI) {
                break;
            }
        }

        if (dap_cmd_moves_data(USB_Request[USB_RequestIndexO][0])) {
            led_activity();
        }

        USB_RespSize[USB_ResponseIndexI] =
            (uint16_t)DAP_ExecuteCommand(USB_Request[USB_RequestIndexO],
                                         USB_Response[USB_ResponseIndexI]);

        USB_RequestIndexO++;
        if (USB_RequestIndexO == DAP_PACKET_COUNT) {
            USB_RequestIndexO = 0U;
        }
        USB_RequestCountO++;

        if (USB_RequestIdle) {
            if ((uint16_t)(USB_RequestCountI - USB_RequestCountO) != DAP_PACKET_COUNT) {
                USB_RequestIdle = 0U;
                usbd_ep_start_read(0, DAP_OUT_EP, USB_Request[USB_RequestIndexI], dap_out_read_len());
            }
        }

        USB_ResponseIndexI++;
        if (USB_ResponseIndexI == DAP_PACKET_COUNT) {
            USB_ResponseIndexI = 0U;
        }
        USB_ResponseCountI++;

        if (USB_ResponseIdle) {
            if (USB_ResponseCountI != USB_ResponseCountO) {
                n = USB_ResponseIndexO++;
                if (USB_ResponseIndexO == DAP_PACKET_COUNT) {
                    USB_ResponseIndexO = 0U;
                }
                USB_ResponseCountO++;
                USB_ResponseIdle = 0U;
                usbd_ep_start_write(0, DAP_IN_EP, USB_Response[n], USB_RespSize[n]);
            }
        }
    }
}
