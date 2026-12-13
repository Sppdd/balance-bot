/* Host test of the physics and balance law: cc -O2 -o /tmp/sim tests/sim_test.c -lm && /tmp/sim
 * Mirrors the plant: 1 ms steps, the same process noise, a watchdog that cuts the motor. */
#include <assert.h>
#include <stdio.h>
#include "../src/physics.h"
#include "../src/policy.h"

#define NOISE 0.005  /* rad/s of random tilt-rate kick per step, same as the plant */

/* Runs `ms` steps. The controller is missing from step gap_start for gap_ms steps. Returns the
 * step it fell at, or -1. */
typedef double (*controller)(const bot_state *);
static controller ctrl = bot_control;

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
            force = ctrl(&s); since_cmd = 0;
        }
        if (t == shove_at) s.thd += 1.5;
        s.thd += NOISE * bot_noise(&seed);
        bot_step(&s, force, BOT_DT);
        if (fabs(s.th) > *worst_tilt) *worst_tilt = fabs(s.th);
        if (bot_fallen(&s)) return t;
    }
    return -1;
}

/* Episodes the policy never trained on (other seeds): random start, noise, one shove of up to
 * max_shove rad/s. Counts falls; RMS tilt and mean |force| over the episodes that stayed up. */
static void benchmark(const char *name, double max_shove) {
    int falls = 0, n = 1000;
    double tilt2 = 0, effort = 0, steps = 0;
    for (int e = 0; e < n; e++) {
        uint32_t seed = 0xC0FFEEu + 104729u * (uint32_t)e;
        bot_state s = { 0.6 * bot_noise(&seed), 0.4 * bot_noise(&seed),
                        0.2 * bot_noise(&seed), 0.6 * bot_noise(&seed) };
        int shove_at = 1000 + (int)((bot_noise(&seed) + 1.0) * 1500.0);
        double shove = max_shove * bot_noise(&seed), t2 = 0, ef = 0;
        int t;
        for (t = 0; t < 5000; t++) {
            double f = ctrl(&s);
            if (t == shove_at) s.thd += shove;
            s.thd += NOISE * bot_noise(&seed);
            bot_step(&s, f, BOT_DT);
            if (bot_fallen(&s)) break;
            t2 += s.th * s.th; ef += fabs(f);
        }
        if (t < 5000) falls++; else { tilt2 += t2; effort += ef; steps += 5000; }
    }
    printf("  %-14s shoves up to %.1f rad/s: %4d/%d fell, RMS tilt %.4f rad, mean |force| %.2f N\n",
           name, max_shove, falls, n, steps ? sqrt(tilt2 / steps) : 0, steps ? effort / steps : 0);
}

/* Sends the robot to +1.5 m, then to -1.5 m, then home, as llmload's targets would. Returns the
 * worst tilt, or -1 if it fell; *err is how far from each target it ended up, worst case. */
static double follow(double *err) {
    bot_state s = {0};
    uint32_t seed = 777;
    double ref = 0, worst = 0, targets[] = { 1.5, -1.5, 0.0 };
    *err = 0;
    for (int k = 0; k < 3; k++) {
        for (int t = 0; t < 12000; t++) {  /* 12 s per leg: 7.5 s of travel, then settle */
            double v = bot_ref_step(&ref, targets[k]);
            bot_state e = { s.x - ref, s.xd - v, s.th, s.thd };
            double f = ctrl(&e);
            s.thd += NOISE * bot_noise(&seed);
            bot_step(&s, f, BOT_DT);
            if (bot_fallen(&s)) return -1;
            if (fabs(s.th) > worst) worst = fabs(s.th);
        }
        if (fabs(s.x - targets[k]) > *err) *err = fabs(s.x - targets[k]);
    }
    return worst;
}

/* The safety monitor in front of a network, as the controller runs it. Shoves of up to max_shove
 * rad/s at random times over `ms` steps. Returns the step it fell at, or -1; reports trips and
 * whether the network was switched off. */
static double inverted(const bot_state *s) { return -bot_policy(s); }
static double broken(const bot_state *s) { (void)s; return NAN; }
static int guarded(controller net, int ms, double max_shove, uint32_t seed, int counted, safety_monitor *m) {
    bot_state s = {0};
    long run = 0;
    *m = (safety_monitor)SAFETY_INIT;
    for (int t = 0; t < ms; t++) {
        double f = net(&s), backup = bot_control(&s);
        int opp = safety_opposing(&run, f, backup);
        if (safety_step(m, fabs(s.th + SAFE_AHEAD * s.thd), fabs(s.th), fabs(s.thd), isfinite(f), counted && opp))
            f = backup;
        if (t % 2500 == 2000) s.thd += max_shove * bot_noise(&seed);
        s.thd += NOISE * bot_noise(&seed);
        bot_step(&s, f, BOT_DT);
        if (bot_fallen(&s)) return t;
    }
    return -1;
}

static void safety_suite(void) {
    safety_monitor m;
    printf("safety monitor\n");
    unsigned trips = 0;
    for (uint32_t e = 0; e < 200; e++) {  /* a healthy network, dashboard shoves: never trips */
        assert(guarded(bot_policy, 20000, 1.5, 4242 + e, 1, &m) == -1);
        trips += m.trips;
    }
    assert(trips == 0);
    printf("  healthy network, 200 runs of 20 s with 1.5 rad/s shoves: 0 trips\n");
    unsigned blamed = 0; trips = 0;
    for (uint32_t e = 0; e < 200; e++) {  /* hard shoves: the backup may take over, never blaming it */
        assert(guarded(bot_policy, 20000, 3.0, 4242 + e, 1, &m) == -1 && !m.disabled);
        trips += m.trips; blamed += m.blamed;
    }
    assert(blamed == 0);
    printf("  healthy network, 3.0 rad/s shoves: 0/200 fell, backup took over %u times, never blamed it\n", trips);
    for (uint32_t e = 0; e < 200; e++) {  /* an inverted network: caught, then switched off */
        assert(guarded(inverted, 20000, 1.5, 4242 + e, 1, &m) == -1);
        assert(m.disabled && m.trips == SAFE_TRIPS);
    }
    printf("  inverted network (a bad update): 0/200 fell, switched off after %d trips every time\n", SAFE_TRIPS);
    assert(guarded(broken, 20000, 1.5, 1, 1, &m) == -1 && m.trips == 1 && m.disabled);
    printf("  network that outputs NaN: switched off on the first sample, no fall\n");
    assert(guarded(inverted, 20000, 1.5, 1, 0, &m) == -1 && !m.disabled && m.blamed == 0);
    printf("  trips after missed deadlines do not count against the network\n");
}

static void suite(const char *name) {
    double tilt;
    printf("%s\n", name);
    assert(run(10000, 0, 0, 2000, &tilt) == -1);  /* balances 10 s, survives a shove */
    printf("  balanced 10 s with a shove: worst tilt %.3f rad\n", tilt);
    int survivable = 0;                            /* longest controller outage it rides out */
    for (int gap = 5; gap <= 1000; gap += 5)
        if (run(4000, 1000, gap, -1, &tilt) == -1) survivable = gap; else break;
    assert(survivable >= 20);
    printf("  survives a controller outage of up to %d ms\n", survivable);
    benchmark(name, 1.5);
    benchmark(name, 2.5);
    double err, worst = follow(&err);
    assert(worst >= 0 && err < 0.05);
    printf("  drives to +1.5 m, -1.5 m and home: ends within %.3f m of each, worst tilt %.3f rad\n", err, worst);
}

int main(void) {
    double tilt;
    int fell = run(10000, 0, 10000, -1, &tilt);   /* no controller at all */
    assert(fell > 0 && fell < 4000);
    printf("no controller: fell after %d ms\n", fell);

    /* Two axes: each leaning 0.5 rad is under the 0.7 rad limit, but together it is 0.71 rad. */
    bot_state lean[2] = { { .th = 0.5 }, { .th = 0.5 } };
    assert(!bot_fallen(&lean[0]) && bot_fallen2(lean));
    printf("leaning 0.5 rad on both axes counts as fallen (0.71 rad in total)\n");

    ctrl = bot_control; suite("state feedback (hand-designed)");
    ctrl = bot_policy;  suite("neural policy (trained)");
    safety_suite();
    return 0;
}
