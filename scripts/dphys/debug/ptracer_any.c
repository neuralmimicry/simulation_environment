// SPDX-FileCopyrightText: masterkiga
// SPDX-License-Identifier: MIT
//
// LD_PRELOAD helper for hang diagnosis in test runs only. Under Yama
// ptrace_scope=1 only an ancestor may attach a debugger; this lets any
// process of the same user attach to the Webots worker, so the worker agent
// can take a backtrace of a hung Webots before it fences it.
//   cc -shared -fPIC -O2 -o libptracer_any.so ptracer_any.c
#include <sys/prctl.h>

#ifndef PR_SET_PTRACER
#define PR_SET_PTRACER 0x59616d61
#endif
#ifndef PR_SET_PTRACER_ANY
#define PR_SET_PTRACER_ANY ((unsigned long)-1)
#endif

__attribute__((constructor)) static void nm_ptracer_any(void) {
  prctl(PR_SET_PTRACER, PR_SET_PTRACER_ANY, 0, 0, 0);
}
