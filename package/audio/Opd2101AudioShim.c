// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPD2101 shims for the j716f audio stack: the two symbols the j716f tree provided
// from its storage and SLPI drivers, which OPD2101 does not have yet.
#include <stdint.h>

extern int native_ufs_read_lun_lba(uint8_t lun, uint64_t lba, uint32_t blocks, void *dst);

int j716f_ufs_read_lun0(uint64_t lba4k, uint32_t count4k, uint8_t *dst)
{
    /* OPD2101 LUN0 (sda in Android) holds persist/super partitions. */
    return native_ufs_read_lun_lba(0, lba4k, count4k, dst) == 0 ? 0 : -5;
}

int j716f_ufs_read_lun4(uint64_t lba4k, uint32_t count4k, uint8_t *dst)
{
    /* OPD2101 LUN4 (sde in Android) is the modem/firmware LUN. */
    return native_ufs_read_lun_lba(4, lba4k, count4k, dst) == 0 ? 0 : -5;
}
