// Reads the simulated SD card image with the same FatFs the STM32 uses.
//   sd_tool <image> ls            -> name size
//   sd_tool <image> cat <file>    -> file contents
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>
extern "C" {
#include "ff.h"
#include "diskio.h"
}
static int fd = -1;
extern "C" DSTATUS disk_status(BYTE) { return fd >= 0 ? 0 : STA_NOINIT; }
extern "C" DSTATUS disk_initialize(BYTE) { return fd >= 0 ? 0 : STA_NOINIT; }
extern "C" DRESULT disk_read(BYTE, BYTE *b, DWORD s, UINT c) { return pread(fd, b, c * 512, (off_t)s * 512) == (ssize_t)(c * 512) ? RES_OK : RES_ERROR; }
extern "C" DRESULT disk_write(BYTE, const BYTE *, DWORD, UINT) { return RES_WRPRT; }
extern "C" DRESULT disk_ioctl(BYTE, BYTE cmd, void *buff) {
    struct stat st{}; fstat(fd, &st);
    if (cmd == GET_SECTOR_COUNT) { *(DWORD *)buff = (DWORD)(st.st_size / 512); return RES_OK; }
    if (cmd == GET_SECTOR_SIZE) { *(WORD *)buff = 512; return RES_OK; }
    return RES_OK;
}
int main(int argc, char **argv) {
    if (argc < 3) { std::fprintf(stderr, "usage: sd_tool <image> ls | cat <file>\n"); return 2; }
    fd = open(argv[1], O_RDONLY);
    static FATFS fs;
    if (fd < 0 || f_mount(&fs, "", 1) != FR_OK) { std::fprintf(stderr, "cannot mount %s\n", argv[1]); return 1; }
    if (!std::strcmp(argv[2], "ls")) {
        DIR d; FILINFO fi;
        if (f_opendir(&d, "/") != FR_OK) return 1;
        while (f_readdir(&d, &fi) == FR_OK && fi.fname[0]) std::printf("%s %lu\n", fi.fname, (unsigned long)fi.fsize);
        return 0;
    }
    if (!std::strcmp(argv[2], "cat") && argc > 3) {
        FIL f; char b[4096]; UINT n;
        if (f_open(&f, argv[3], FA_READ) != FR_OK) return 1;
        while (f_read(&f, b, sizeof(b), &n) == FR_OK && n) fwrite(b, 1, n, stdout);
        return 0;
    }
    return 2;
}
