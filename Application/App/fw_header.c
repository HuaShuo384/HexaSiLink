/**
 * @file    fw_header.c
 * @brief   镜像头占位（0x4000，256 B）。
 *
 * 链接后由 tools/patch_image_header.py 覆盖为真实的 magic/长度/CRC/版本，
 * 所以这里的内容只是占位。放在 App/ 下是为了让 MRS 工程自动编译到它。
 */
#include <stdint.h>

__attribute__((section(".image_header"), used, aligned(4)))
const uint8_t g_fw_image_header[256] = { 0 };
