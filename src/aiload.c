/* aiload: a stand-in for an on-board vision model. One thread per CPU runs dense multiply-adds
 * forever at PRIO_AI_LOAD, so every CPU is busy with work that is important, but less
 * important than staying upright. The plant starts and kills it from the dashboard. */
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <string.h>
#include <sys/syspage.h>
#include "protocol.h"

#define N 64

static void *infer(void *unused) {
    static __thread float a[N][N], b[N][N], c[N][N];
    for (int i = 0; i < N; i++)
        for (int j = 0; j < N; j++) { a[i][j] = (float)(i + j) / N; b[i][j] = (float)(i - j) / N; }
    for (;;)  /* one "layer" after another: c = a * b, then feed c back in */
        for (int i = 0; i < N; i++)
            for (int j = 0; j < N; j++) {
                float sum = 0;
                for (int k = 0; k < N; k++) sum += a[i][k] * b[k][j];
                c[i][j] = sum;
                a[i][j] = c[i][j] * 0.5f + 0.1f;
            }
    return NULL;
}

int main(void) {
    int n = _syspage_ptr->num_cpu;
    pthread_t t[64];
    if (n > 64) n = 64;
    for (int i = 0; i < n; i++) {
        pthread_attr_t attr;
        struct sched_param param = { .sched_priority = PRIO_AI_LOAD };
        pthread_attr_init(&attr);
        pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
        pthread_attr_setschedpolicy(&attr, SCHED_FIFO);
        pthread_attr_setschedparam(&attr, &param);
        int e = pthread_create(&t[i], &attr, infer, NULL);
        if (e) { fprintf(stderr, "aiload: pthread_create: %s\n", strerror(e)); return 1; }
    }
    pthread_join(t[0], NULL);
    return 0;
}
