// SPDX-License-Identifier: MulanPSL-2.0
/*
 * libmapping_autotrim.so — return freed RTAB-Map pages to the OS.
 *
 * RTAB-Map's MemoryThr bounds the working memory: old signatures are moved to
 * SQLite and deleted from the in-process maps. The freed C++ objects still sit
 * in glibc arenas, so RSS/PSS climbs for the whole run even though RTAB-Map's
 * own `Memory/RAM_estimated` stays flat (e.g. 59 MB estimated vs 630 MB RSS).
 * A periodic malloc_trim(0) releases those free pages.
 *
 * Build (also done automatically by scripts/build.sh):
 *   scripts/build_mapping_autotrim.sh
 *
 * Enable by preloading it into the rtabmap process:
 *   LD_PRELOAD=<package>/scripts/libmapping_autotrim.so
 *   AUTOTRIM_ONLY=component_conta  # only arm in the 15-character Linux comm name
 *   AUTOTRIM_INTERVAL_S=30         # default 30
 *
 * The constructor deliberately does nothing in python/ros2 launch and only
 * arms itself when /proc/self/comm equals AUTOTRIM_ONLY. This matters because
 * LD_PRELOAD is inherited by every child of `ros2 launch`.
 */
#define _GNU_SOURCE
#include <malloc.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static void *trim_loop(void *arg) {
    const int interval = *(int *)arg;
    free(arg);
    for (;;) {
        sleep((unsigned)interval);
        malloc_trim(0);
    }
    return NULL;
}

__attribute__((constructor))
static void autotrim_init(void) {
    const char *only = getenv("AUTOTRIM_ONLY");
    if (only && *only) {
        char comm[64] = {0};
        FILE *f = fopen("/proc/self/comm", "r");
        if (!f) {
            return;
        }
        if (!fgets(comm, sizeof(comm), f)) {
            fclose(f);
            return;
        }
        fclose(f);
        comm[strcspn(comm, "\n")] = '\0';
        if (strcmp(comm, only) != 0) {
            return;
        }
    }

    int interval = 30;
    const char *env = getenv("AUTOTRIM_INTERVAL_S");
    if (env) {
        int v = atoi(env);
        if (v > 0) {
            interval = v;
        }
    }

    int *arg = malloc(sizeof(*arg));
    if (!arg) {
        return;
    }
    *arg = interval;
    pthread_t tid;
    if (pthread_create(&tid, NULL, trim_loop, arg) == 0) {
        pthread_detach(tid);
    } else {
        free(arg);
    }
}
