/* Host test of the physics and balance law: cc -O2 -o /tmp/sim tests/sim_test.c -lm && /tmp/sim
 * Mirrors the plant: 1 ms steps, the same process noise, a watchdog that cuts the motor. */
#include <assert.h>
#include <stdio.h>
#include "../src/physics.h"

#define NOISE 0.005  /* rad/s of random tilt-rate kick per step, same as the plant */

/* Runs `ms` steps. The controller is missing from step gap_start for gap_ms steps. Returns the
 * step it fell at, or -1. */
static int run(int ms, int gap_start, int gap_ms, int shove_at, double *worst_tilt) {
    bot_state s = {0};
    uint32_t seed = 12345;
    double force = 0;
    int since_cmd = 0;
    *worst_tilt = 0;
    for (int t = 0; t < ms; t++) {
        if (t >= gap_start && t < gap_start + gap_ms) {
            if (++since_cmd > 3) force = 0;  /* plant watchdog: no command for 3 ms, motor off */
        } else {
            force = bot_control(&s); since_cmd = 0;
        }
        if (t == shove_at) s.thd += 1.5;
        s.thd += NOISE * bot_noise(&seed);
        bot_step(&s, force, BOT_DT);
        if (fabs(s.th) > *worst_tilt) *worst_tilt = fabs(s.th);
        if (bot_fallen(&s)) return t;
    }
    return -1;
}

int main(void) {
    double tilt;

    assert(run(10000, 0, 0, 2000, &tilt) == -1);  /* balances 10 s, survives a shove */
    printf("balanced 10 s with a shove: worst tilt %.3f rad\n", tilt);

    int fell = run(10000, 0, 10000, -1, &tilt);   /* no controller at all */
    assert(fell > 0 && fell < 4000);
    printf("no controller: fell after %d ms\n", fell);

    int survivable = 0;                            /* longest controller outage it rides out */
    for (int gap = 5; gap <= 1000; gap += 5)
        if (run(4000, 1000, gap, -1, &tilt) == -1) survivable = gap; else break;
    assert(survivable >= 20);
    printf("survives a controller outage of up to %d ms\n", survivable);
    return 0;
}
