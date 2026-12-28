#ifndef __COMMON_BACKTRACE_H__
#define __COMMON_BACKTRACE_H__

#include <execinfo.h>
#include <signal.h>
#include "common/log.h"

void PrintTrace(int sig);

#define REGISTER_SEGFAULT_HANDLER do {  \
    signal(SIGSEGV, PrintTrace);        \
    signal(SIGINT, PrintTrace);         \
    signal(SIGABRT, PrintTrace);        \
    signal(SIGFPE, PrintTrace);         \
    signal(SIGILL, PrintTrace);         \
    signal(SIGBUS, PrintTrace);         \
    signal(SIGQUIT, PrintTrace);        \
    signal(SIGUSR1, PrintTrace);        \
    signal(SIGUSR2, PrintTrace);        \
    signal(SIGTERM, SIG_DFL);           \
} while(0);

#endif // __COMMON_BACKTRACE_H__