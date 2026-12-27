// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPD2101 shims for the j716f audio stack: the two symbols the j716f tree provided
// from its storage and SLPI drivers, which OPD2101 does not have yet.
#include <stdint.h>

int j716f_ufs_read_lun4(uint64_t lba4k, uint32_t count4k, uint8_t *dst)
{
    (void)lba4k; (void)count4k; (void)dst;
    return -38; /* ENOSYS: no UFS LUN4 reader wired on OPD2101 yet */
}

void j716f_slpi_on_ipcc(uint32_t ipcc_id)
{
    (void)ipcc_id;
}
