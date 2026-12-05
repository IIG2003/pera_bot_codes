#ifndef PERABOTS_SD_DISK_H
#define PERABOTS_SD_DISK_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

int     sd_disk_init(void);       /* 1 = card ready (4-bit, else 1-bit fallback) */
void    sd_disk_deinit(void);
int     sd_disk_ready(void);
uint8_t sd_disk_bus_width(void);  /* 4, 1 or 0 (no card) */
int     sd_disk_last_error(void); /* HAL_SD ErrorCode of the last failure */
int     sd_disk_busy(void);       /* 1 = card still programming (non-blocking check) */

#ifdef __cplusplus
}
#endif

#endif
