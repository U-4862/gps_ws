/*
 * fake_serial.c —— 测试专用 LD_PRELOAD 垫片
 *
 * 目的：让把 "/dev/ttyUSB0" 写死在全局构造函数里的程序（Gps_node.cpp:25）
 *       可以在没有硬件的情况下被捕到一根 pty 上跑。
 *
 * 用法：
 *   gcc -shared -fPIC -O2 -o libfake_serial.so fake_serial.c -ldl
 *   GPS_FAKE_SERIAL=/dev/pts/7 LD_PRELOAD=./libfake_serial.so ./gps_pp_test
 *
 * 这个垫片只改 open() 的路径字符串，**不模拟任何串口语义**——波特率、原始模式、
 * tcdrain 全部照旧走内核 pty 的真实行为。所以它测的是真二进制，不是替身。
 *
 * 只在测试进程内生效，不装系统、不改 /dev、不需要 root。
 */
#define _GNU_SOURCE
#include <dlfcn.h>
#include <fcntl.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>

/* 被劫持的目标路径。改这一行就能换成别的写死路径。 */
static const char *const kTarget = "/dev/ttyUSB0";

static const char *redirect_path(const char *path)
{
    const char *fake;

    if (path == NULL) {
        return NULL;
    }
    fake = getenv("GPS_FAKE_SERIAL");
    if (fake == NULL || fake[0] == '\0') {
        return path;                    /* 没配环境变量 → 原样放行 */
    }
    if (strcmp(path, kTarget) == 0) {
        return fake;
    }
    return path;
}

#define WRAP(name, sig, call)                                   \
    sig                                                         \
    {                                                           \
        static void *real = NULL;                               \
        if (real == NULL) {                                     \
            real = dlsym(RTLD_NEXT, name);                      \
        }                                                       \
        return ((__typeof__(&call))real) call;                  \
    }

typedef int (*open_fn)(const char *, int, ...);

static int open_impl(const char *real_name, const char *path, int flags, mode_t mode)
{
    static void *cached[2] = {NULL, NULL};
    open_fn real;
    int slot = 0;

    if (real_name[5] == '6') {
        slot = 1;                       /* "open64" */
    }
    if (cached[slot] == NULL) {
        cached[slot] = dlsym(RTLD_NEXT, real_name);
    }
    real = (open_fn)cached[slot];
    if (real == NULL) {
        return -1;
    }
    path = redirect_path(path);
    /* 第三个参数只在 O_CREAT / O_TMPFILE 时有意义，但 glibc 的 open 是变参，
       传进去无害（标准做法，见 man 3 open）。 */
    return real(path, flags, mode);
}

int open(const char *path, int flags, ...)
{
    mode_t mode = 0;
    va_list ap;

    if (flags & (O_CREAT | O_TMPFILE)) {
        va_start(ap, flags);
        mode = (mode_t)va_arg(ap, int);
        va_end(ap);
    }
    return open_impl("open", path, flags, mode);
}

int open64(const char *path, int flags, ...)
{
    mode_t mode = 0;
    va_list ap;

    if (flags & (O_CREAT | O_TMPFILE)) {
        va_start(ap, flags);
        mode = (mode_t)va_arg(ap, int);
        va_end(ap);
    }
    return open_impl("open64", path, flags, mode);
}

/* 开了 _FORTIFY_SOURCE 的代码走这里 */
int __open_2(const char *path, int flags)
{
    return open_impl("open", path, flags, 0);
}

int __open64_2(const char *path, int flags)
{
    return open_impl("open64", path, flags, 0);
}
