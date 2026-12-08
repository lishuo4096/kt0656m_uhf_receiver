#include "main.h"
#include <sys/stat.h>
#include <stddef.h>
#include <stdint.h>
#include <errno.h>
/* This firmware uses Console_Print rather than file descriptors. */
int _close(int fd) { (void)fd; errno=EBADF; return -1; }
int _fstat(int fd,struct stat *st) { (void)fd; st->st_mode=S_IFCHR; return 0; }
int _isatty(int fd) { return fd>=0 && fd<=2; }
int _lseek(int fd,int offset,int whence) { (void)fd;(void)offset;(void)whence; errno=ESPIPE; return -1; }
int _read(int fd,char *buffer,int len) { (void)fd;(void)buffer;(void)len; errno=ENOSYS; return -1; }
int _write(int fd,const char *buffer,int len) { (void)fd;(void)buffer;(void)len; errno=ENOSYS; return -1; }
int _getpid(void) { return 1; }
int _kill(int pid,int sig) { (void)pid;(void)sig; errno=EINVAL; return -1; }
void _exit(int status) { (void)status; for(;;) { /* watchdog reports a failed runtime */ } }
void *_sbrk(ptrdiff_t count)
{
    extern char _end;
    static unsigned used;
    if(count<0 || (size_t)count>512U-used) { errno=ENOMEM; return (void *)-1; }
    void *result=&_end+used; used+=(unsigned)count; return result;
}
