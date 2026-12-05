/* FatFs R0.12c configuration for the PeraBots STM32H743 SD logger (no RTOS, 8.3 names, FAT32) */
#define _FFCONF 68300

#define _FS_READONLY   0
#define _FS_MINIMIZE   0
#define _USE_STRFUNC   0
#define _USE_FIND      0
#ifdef PB_SIM
#define _USE_MKFS      1     /* SIL simulator formats its virtual card image */
#else
#define _USE_MKFS      0
#endif
#define _USE_FASTSEEK  0
#define _USE_EXPAND    0
#define _USE_CHMOD     0
#define _USE_LABEL     0
#define _USE_FORWARD   0

#define _CODE_PAGE     437
#define _USE_LFN       0     /* 8.3 names (LOG00001.CSV): no Unicode tables, small and fast */
#define _MAX_LFN       255
#define _LFN_UNICODE   0
#define _STRF_ENCODE   0
#define _FS_RPATH      0

#define _VOLUMES       1
#define _STR_VOLUME_ID 0
#define _VOLUME_STRS   "SD"
#define _MULTI_PARTITION 0
#define _MIN_SS        512
#define _MAX_SS        512
#define _USE_TRIM      0
#define _FS_NOFSINFO   0

#define _FS_TINY       0
#define _FS_EXFAT      0     /* 4 GB card = FAT32 */
#define _FS_NORTC      1     /* No RTC battery: fixed timestamp */
#define _NORTC_MON     12
#define _NORTC_MDAY    12
#define _NORTC_YEAR    2026
#define _FS_LOCK       0
#define _FS_REENTRANT  0
#define _FS_TIMEOUT    1000
#define _SYNC_t        void*
