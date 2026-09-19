/* Minimal newlib syscall glue for the GCC build.
 * Keil's Hiwonder/Misc/syscall.c is ARMCC-specific; this preserves its
 * useful behavior by routing stdout/stderr to SEGGER RTT.
 */
#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/stat.h>
#include <sys/types.h>
#include "SEGGER_RTT.h"

extern char _end;
extern char _estack;
static char *heap_end;

int _write(int fd, const void *buf, size_t len) {
    (void)fd;
    return (int)SEGGER_RTT_Write(0, buf, (unsigned)len);
}

int _read(int fd, void *buf, size_t len) {
    (void)fd; (void)buf; (void)len;
    return 0;
}

void *_sbrk(ptrdiff_t incr) {
    if (heap_end == NULL) heap_end = &_end;
    char *prev = heap_end;
    char *next = heap_end + incr;
    /* Keep a conservative guard below the main stack top. */
    if (next >= (&_estack - 1024)) {
        errno = ENOMEM;
        return (void *)-1;
    }
    heap_end = next;
    return prev;
}

int _close(int fd) { (void)fd; return -1; }
int _fstat(int fd, struct stat *st) {
    (void)fd;
    if (st) st->st_mode = S_IFCHR;
    return 0;
}
int _isatty(int fd) { (void)fd; return 1; }
off_t _lseek(int fd, off_t ptr, int dir) {
    (void)fd; (void)ptr; (void)dir; return 0;
}
int _getpid(void) { return 1; }
int _kill(int pid, int sig) { (void)pid; (void)sig; errno = EINVAL; return -1; }
void _exit(int status) { (void)status; for (;;) {} }
