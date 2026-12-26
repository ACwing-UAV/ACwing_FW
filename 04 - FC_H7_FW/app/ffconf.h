/**
 * @file  ffconf.h
 * @brief Options of FatFs (vendor/fatfs): one volume, short names, FAT12/16/32. It is used only while the card is prepared.
 *
 * No exFAT: cards above 32 GB must be formatted as FAT32 on the PC. The host test adds FF_USE_MKFS to make its cards.
 */
#define FFCONF_DEF          80386
#define FF_FS_READONLY      0
#define FF_FS_MINIMIZE      0
#define FF_USE_FIND         0
#ifndef FF_USE_MKFS
#define FF_USE_MKFS         0
#endif
#define FF_USE_FASTSEEK     1          /* tells if a file is in one piece */
#define FF_USE_EXPAND       1          /* makes a file in one piece */
#define FF_USE_CHMOD        0
#define FF_USE_LABEL        0
#define FF_USE_FORWARD      0
#define FF_USE_STRFUNC      0
#define FF_PRINT_LLI        0
#define FF_PRINT_FLOAT      0
#define FF_STRF_ENCODE      0
#define FF_CODE_PAGE        437
#define FF_USE_LFN          0
#define FF_MAX_LFN          255
#define FF_LFN_UNICODE      0
#define FF_LFN_BUF          255
#define FF_SFN_BUF          12
#define FF_FS_RPATH         0
#define FF_PATH_DEPTH       10
#define FF_VOLUMES          1
#define FF_STR_VOLUME_ID    0
#define FF_MULTI_PARTITION  0
#define FF_MIN_SS           512
#define FF_MAX_SS           512
#define FF_LBA64            0
#define FF_MIN_GPT          0x10000000
#define FF_USE_TRIM         0
#define FF_FS_TINY          1          /* one buffer for the volume, none for each file */
#define FF_FS_EXFAT         0
#define FF_FS_NORTC         1          /* the FC has no calendar: a fixed date */
#define FF_NORTC_MON        1
#define FF_NORTC_MDAY       1
#define FF_NORTC_YEAR       2026
#define FF_FS_CRTIME        0
#define FF_FS_NOFSINFO      0
#define FF_FS_LOCK          0
#define FF_FS_REENTRANT     0          /* the LogTask only */
#define FF_FS_TIMEOUT       1000
