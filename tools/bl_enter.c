/*
 * bl_enter.c — HexaSiLink 一键进入 Bootloader（U 盘模式）
 *
 * 打开应用的 WinUSB 接口，发 CMSIS-DAP vendor 命令 [0x82][0xA5]，
 * 应用回 [0x82][1] 后置 BKP_DR1=0x0721 并软复位，Bootloader 随即以
 * 0D28:0205 重新枚举并挂 HSDAP 盘。等价于 tools/dfu_enter.py，但不依赖 Python/pyusb。
 *
 * 前提：应用正在运行且 USB 已枚举。应用跑飞/砖化时这条路径无效（需 WCH-LinkE）。
 *
 * 构建（MinGW64，系统自带 WinUSB，不产生第三方 DLL）：
 *   gcc -O2 -Wall -Wextra -static -o build\bl_enter.exe tools\bl_enter.c -lwinusb -lcfgmgr32
 */

#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <cfgmgr32.h>
#include <winusb.h>
#include <stdio.h>
#include <stdlib.h>
#include <wchar.h>
#include <wctype.h>

#define APP_TAG L"vid_0d28&pid_0204"
#define DFU_TAG L"vid_0d28&pid_0205"
#define EP_OUT  0x02
#define EP_IN   0x81

/* GUID_DEVINTERFACE_USB_DEVICE，本地定义免得依赖 libuuid */
static GUID g_usb_if = {
    0xA5DCBF10, 0x6530, 0x11D2,
    { 0x90, 0x1F, 0x00, 0xC0, 0x4F, 0xB9, 0x51, 0xED }
};

/* CMSIS-DAP v2 WinUSB 接口 GUID（设备 MI_00 的 DeviceInterfaceGUIDs）。
 * 不能用上面的 USB 设备 GUID：复合设备只会枚举到 usbccgp 父设备，
 * WinUsb_Initialize 会以 ERROR_INVALID_HANDLE 失败。 */
static GUID g_dap_if = {
    0xCDB3B5AD, 0x293B, 0x4663,
    { 0xAA, 0x36, 0x1A, 0xAE, 0x46, 0x46, 0x37, 0x76 }
};

static int g_quiet;
static int g_verbose;

static void pause_exit(void)
{
    if (g_quiet)
        return;
    printf("\n按回车退出...");
    fflush(stdout);
    getchar();
}

static BOOL str_has_i(const wchar_t *s, const wchar_t *needle)
{
    size_t n = wcslen(needle);

    for (; *s; s++) {
        size_t i = 0;
        while (i < n && s[i] && towlower((wint_t)s[i]) == towlower((wint_t)needle[i]))
            i++;
        if (i == n)
            return TRUE;
    }
    return FALSE;
}

/* 返回多字符串形式的设备接口路径列表，调用者 free。 */
static WCHAR *iface_list(GUID *guid)
{
    ULONG len = 0;
    WCHAR *buf;

    if (CM_Get_Device_Interface_List_SizeW(&len, guid, NULL,
                                           CM_GET_DEVICE_INTERFACE_LIST_PRESENT) != CR_SUCCESS)
        return NULL;
    buf = (WCHAR *)malloc(len * sizeof(WCHAR));
    if (buf == NULL)
        return NULL;
    if (CM_Get_Device_Interface_ListW(guid, NULL, buf, len,
                                      CM_GET_DEVICE_INTERFACE_LIST_PRESENT) != CR_SUCCESS) {
        free(buf);
        return NULL;
    }
    return buf;
}

static BOOL any_device(const wchar_t *tag)
{
    WCHAR *list = iface_list(&g_usb_if);
    BOOL found = FALSE;

    if (list == NULL)
        return FALSE;
    for (WCHAR *p = list; *p; p += wcslen(p) + 1) {
        if (str_has_i(p, tag)) {
            found = TRUE;
            break;
        }
    }
    free(list);
    return found;
}

/* 只接受同时带 vendor bulk OUT 0x02 / IN 0x81 的 WinUSB 接口。 */
static BOOL iface_has_pipes(WINUSB_INTERFACE_HANDLE w)
{
    USB_INTERFACE_DESCRIPTOR desc;
    BOOL in_ok = FALSE, out_ok = FALSE;

    if (!WinUsb_QueryInterfaceSettings(w, 0, &desc))
        return FALSE;
    for (UCHAR i = 0; i < desc.bNumEndpoints; i++) {
        WINUSB_PIPE_INFORMATION pi;
        if (!WinUsb_QueryPipe(w, 0, i, &pi))
            continue;
        if (pi.PipeType == UsbdPipeTypeBulk && pi.PipeId == EP_OUT)
            out_ok = TRUE;
        if (pi.PipeType == UsbdPipeTypeBulk && pi.PipeId == EP_IN)
            in_ok = TRUE;
    }
    return in_ok && out_ok;
}

static BOOL open_app(HANDLE *file, WINUSB_INTERFACE_HANDLE *usb, DWORD *err)
{
    WCHAR *list = iface_list(&g_dap_if);
    BOOL seen = FALSE;
    DWORD keep = ERROR_NOT_FOUND;

    if (list == NULL) {
        *err = ERROR_NOT_FOUND;
        return FALSE;
    }
    for (WCHAR *p = list; *p; p += wcslen(p) + 1) {
        HANDLE h;
        WINUSB_INTERFACE_HANDLE w;

        if (g_verbose)
            printf("[v] iface %ls\n", p);
        if (!str_has_i(p, APP_TAG))
            continue;
        seen = TRUE;
        /* WinUSB 要求句柄以 FILE_FLAG_OVERLAPPED 打开，
         * 否则 WinUsb_Initialize 返回 ERROR_INVALID_HANDLE。 */
        h = CreateFileW(p, GENERIC_READ | GENERIC_WRITE,
                        FILE_SHARE_READ | FILE_SHARE_WRITE, NULL,
                        OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL | FILE_FLAG_OVERLAPPED, NULL);
        if (h == INVALID_HANDLE_VALUE) {
            keep = GetLastError();
            if (g_verbose)
                printf("[v]   CreateFile err=%lu\n", keep);
            continue;
        }
        if (!WinUsb_Initialize(h, &w)) {
            keep = GetLastError();
            if (g_verbose)
                printf("[v]   WinUsb_Initialize err=%lu\n", keep);
            CloseHandle(h);
            continue;
        }
        if (!iface_has_pipes(w)) {
            WinUsb_Free(w);
            CloseHandle(h);
            continue;
        }
        *file = h;
        *usb = w;
        free(list);
        return TRUE;
    }
    free(list);
    *err = seen ? keep : ERROR_NOT_FOUND;
    return FALSE;
}

static void set_timeout(WINUSB_INTERFACE_HANDLE w, UCHAR ep, ULONG ms)
{
    WinUsb_SetPipePolicy(w, ep, PIPE_TRANSFER_TIMEOUT, sizeof(ms), &ms);
}

static BOOL find_volume(WCHAR *out, DWORD cch)
{
    WCHAR drives[512];
    DWORD n = GetLogicalDriveStringsW(ARRAYSIZE(drives) - 1, drives);

    if (n == 0)
        return FALSE;
    for (WCHAR *p = drives; *p; p += wcslen(p) + 1) {
        WCHAR label[64];
        if (GetVolumeInformationW(p, label, ARRAYSIZE(label), NULL, NULL, NULL, NULL, 0) &&
            _wcsicmp(label, L"HexaSiLink") == 0) {
            wcsncpy(out, p, cch - 1);
            out[cch - 1] = L'\0';
            return TRUE;
        }
    }
    return FALSE;
}

int main(int argc, char **argv)
{
    HANDLE file = INVALID_HANDLE_VALUE;
    WINUSB_INTERFACE_HANDLE usb = NULL;
    DWORD err = 0;
    BYTE buf[512];
    ULONG n = 0, sent = 0;
    WCHAR vol[8];

    SetConsoleTitleW(L"HexaSiLink - 进入 Bootloader");
    SetConsoleOutputCP(65001);
    SetConsoleCP(65001);
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "-q") == 0)
            g_quiet = 1;
        else if (strcmp(argv[i], "-v") == 0)
            g_verbose = 1;
    }

    printf("HexaSiLink 一键进入 Bootloader\n");
    printf("通过 CMSIS-DAP vendor 0x82 让应用软复位进 U 盘模式\n\n");

    if (any_device(DFU_TAG)) {
        printf("[i] 探针已经在 Bootloader（0D28:0205），无需操作。\n");
        pause_exit();
        return 0;
    }

    if (!open_app(&file, &usb, &err)) {
        if (err == ERROR_NOT_FOUND) {
            printf("[x] 没找到探针 0D28:0204。\n"
                   "    确认应用在运行、USB 已枚举（蓝色 STA 灯亮）；\n"
                   "    若已在 U 盘模式则不需要本工具。\n");
        } else if (err == ERROR_ACCESS_DENIED || err == ERROR_SHARING_VIOLATION) {
            printf("[x] 设备被其他程序占用（Keil / pyOCD / OpenOCD / 串口工具），关闭后重试。\n");
        } else {
            printf("[x] 打开 WinUSB 接口失败（错误 %lu）。\n", err);
        }
        pause_exit();
        return 1;
    }
    printf("[+] 已连接探针（WinUSB）\n");

    /* 丢掉上一次会话残留的 IN 数据；没有数据时读超时即结束。 */
    set_timeout(usb, EP_IN, 50);
    for (int i = 0; i < 4; i++) {
        if (!WinUsb_ReadPipe(usb, EP_IN, buf, sizeof(buf), &n, NULL) || n == 0)
            break;
    }

    set_timeout(usb, EP_OUT, 800);
    if (!WinUsb_WritePipe(usb, EP_OUT, (PUCHAR)"\x82\xA5", 2, &sent, NULL)) {
        printf("[x] 发送 0x82 失败（错误 %lu）。\n", GetLastError());
        WinUsb_Free(usb);
        CloseHandle(file);
        pause_exit();
        return 1;
    }
    printf("[+] 已发送 0x82/0xA5，等待设备复位...\n");

    set_timeout(usb, EP_IN, 500);
    if (WinUsb_ReadPipe(usb, EP_IN, buf, sizeof(buf), &n, NULL) && n >= 2)
        printf("[+] 响应：%02X %02X\n", buf[0], buf[1]);
    WinUsb_Free(usb);
    CloseHandle(file);

    for (int t = 0; t < 40; t++) {                  /* 最多 10 s */
        if (any_device(DFU_TAG)) {
            printf("[+] 已进入 Bootloader（0D28:0205）\n");
            for (int k = 0; k < 20; k++) {          /* U 盘最多再等 5 s */
                if (find_volume(vol, ARRAYSIZE(vol))) {
                    printf("[+] HexaSiLink 盘已出现：%ls\n", vol);
                    break;
                }
                Sleep(250);
            }
            pause_exit();
            return 0;
        }
        Sleep(250);
    }

    printf("[x] 已发送请求，但 10 s 内没等到 0D28:0205。\n"
           "    检查应用固件是否支持 0x82，或换一条 USB 线/端口。\n");
    pause_exit();
    return 1;
}