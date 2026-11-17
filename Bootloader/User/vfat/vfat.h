/**
 * @file    vfat.h
 * @brief   只读元数据 + 单文件可写数据区的微型 FAT12 卷（2048 B 逻辑扇区）。
 *
 * 卷布局（逻辑扇区 2048 B）：
 *   LBA 0      引导扇区（BPB：2048 B/扇区、1 扇区/簇、保留 1、2 个 FAT、
 *              根目录 128 项、总扇区 62）
 *   LBA 1-2    两份 FAT12（簇 2 = INFO.TXT 已分配；簇 3..58 空闲）
 *   LBA 3-4    根目录（卷标 + INFO.TXT，其余为空）
 *   LBA 5      INFO.TXT（簇 2）
 *   LBA 6-61   固件窗口（簇 3..58，56 × 2048 B = 112 KB）
 *
 * 写入语义：文件首簇从主机写的根目录项里取（Windows 会先在卷上创建
 * System Volume Information，占掉一个簇，所以固定"从簇 3 开始"不成立）。
 * 数据块按 (lba - 首簇对应 LBA) 映射到镜像偏移，重写/乱序都幂等。
 * 头部 magic 不对的文件整盘拒收，一个字节也不写 flash。
 */

#ifndef __VFAT_H__
#define __VFAT_H__

#include <stdint.h>

/* MSC 的 READ CAPACITY 与卷几何共用这两个数，避免两处各写一份 */
#define VFAT_SECTOR_SIZE    2048u
#define VFAT_SECTOR_COUNT   62u

void     vfat_init(void);
uint32_t vfat_read(uint32_t lba, uint8_t *buf, uint32_t len);
uint32_t vfat_write(uint32_t lba, uint8_t *buf, uint32_t len);

/** @brief 自上次调用以来是否收到过固件数据块（用于"写完等 1 s"计时） */
uint8_t  vfat_consume_write(void);

/** @brief 镜像是否已完整且 CRC32 通过 */
uint8_t  vfat_image_ok(void);

#endif /* __VFAT_H__ */
