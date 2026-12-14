/* The reference for tests/port_test.mjs: the plant's physics step and the controller's loop
 * from src/plant.c and src/controller.c, without QNX, driven by the same scripted commands as
 * the test drives web/sim.js. Prints the state every 10 ms; the test compares the two. */
#include <stdio.h>
#include <string.h>
#include "../src/physics.h"
#include "../src/policy.h"

#define NOISE 0.005
#define SENSOR_NOISE 0.001
#define SHOVE 1.5

static bot_state body[2];
static uint32_t seed = 12345;
static double force[2], shove[2], target[2];
static uint64_t seq, last_cmd, fallen_since;
static int fallen, law = 1, safe, nn_off;
static unsigned falls, trips;

static void stand_up(void) {
    body[0] = (bot_state){ .th = 0.02 * bot_noise(&seed) };
    body[1] = (bot_state){ .th = 0.02 * bot_noise(&seed) };
    fallen = 0;
}

static void command(const char *q) {
    if (!strcmp(q, "shove_left")) shove[0] -= SHOVE;
    else if (!strcmp(q, "shove_right")) shove[0] += SHOVE;
    else if (!strcmp(q, "shove_fwd")) shove[1] += SHOVE;
    else if (!strcmp(q, "shove_back")) shove[1] -= SHOVE;
    else if (!strcmp(q, "reset")) stand_up();
    else if (!strcmp(q, "law_nn")) { law = 1; nn_off = 0; }
    else if (!strcmp(q, "law_bad")) { law = 2; nn_off = 0; }
    else if (!strcmp(q, "law_sf")) law = 0;
    else if (!strcmp(q, "goto&x=1&y=1")) target[0] = target[1] = 1;
}

int main(void) {
    struct { long at; const char *q; } script[] = {
        { 1000, "shove_right" }, { 3000, "shove_fwd" }, { 4000, "goto&x=1&y=1" }, { 8000, "law_bad" },
        { 13000, "law_nn" }, { 16000, "law_sf" }, { 18000, "shove_left" }, { 18001, "shove_left" },
        { 18002, "shove_left" }, { 21000, "law_nn" }, { 23000, "reset" },
    };
    int next = 0, n = sizeof script / sizeof script[0];
    /* the controller's own state */
    int c_law = 1, have_ref = 0;
    safety_monitor mon = SAFETY_INIT;
    long oppose[2] = {0};
    double ref[2] = {0}, c_target[2] = {0};

    stand_up();
    for (long ms = 0; ms < 25000; ms++) {
        while (next < n && script[next].at == ms) command(script[next++].q);
        /* plant: step_locked() */
        if (seq - last_cmd > 3) force[0] = force[1] = 0;
        if (fallen) { if (seq - fallen_since >= 2000) stand_up(); }
        else {
            for (int a = 0; a < 2; a++) {
                body[a].thd += NOISE * bot_noise(&seed) + shove[a];
                shove[a] = 0;
                bot_step(&body[a], force[a], BOT_DT);
            }
            if (bot_fallen2(body)) { fallen = 1; fallen_since = seq; falls++; }
        }
        seq++;
        bot_state s[2];
        for (int a = 0; a < 2; a++) { s[a] = body[a]; s[a].th += SENSOR_NOISE * bot_noise(&seed); }

        /* controller: one pass of its loop */
        double f[2], nn[2];
        bot_state est[2];
        for (int a = 0; a < 2; a++) {
            if (!have_ref || fabs(s[a].x - ref[a]) > 0.5) { ref[a] = s[a].x; if (!have_ref) c_target[a] = s[a].x; }
            double v = bot_ref_step(&ref[a], c_target[a]);
            est[a] = (bot_state){ s[a].x - ref[a], s[a].xd - v, s[a].th, s[a].thd };
            f[a] = bot_control(&est[a]);
            nn[a] = c_law == 0 ? 0 : c_law == 2 ? -bot_policy(&est[a]) : bot_policy(&est[a]);
        }
        int flags = 0;
        if (c_law != 0) {
            int ok = isfinite(nn[0]) && isfinite(nn[1]);
            int o0 = safety_opposing(&oppose[0], nn[0], f[0]), o1 = safety_opposing(&oppose[1], nn[1], f[1]);
            double ahead = hypot(s[0].th + SAFE_AHEAD * s[0].thd, s[1].th + SAFE_AHEAD * s[1].thd);
            if (!safety_step(&mon, ahead, hypot(s[0].th, s[1].th), hypot(s[0].thd, s[1].thd), ok, o0 || o1)) {
                f[0] = nn[0]; f[1] = nn[1];
            }
            flags = (mon.active ? 1 : 0) | (mon.disabled ? 2 : 0);
        }
        have_ref = 1;

        /* plant: handle_motor_cmd(), then the controller reads the reply */
        force[0] = bot_clamp(f[0]); force[1] = bot_clamp(f[1]); last_cmd = seq;
        if ((flags & 1) && !safe) trips++;
        safe = flags & 1;
        if ((flags & 2) && law != 0) { law = 0; nn_off = 1; }
        if (law != c_law && law != 0) mon = (safety_monitor)SAFETY_INIT;
        c_law = law; c_target[0] = target[0]; c_target[1] = target[1];

        if (seq % 10 == 0)
            printf("%llu %.9f %.9f %.9f %.9f %.6f %.6f %d %d %d %d %u %u\n", (unsigned long long)seq,
                   body[0].x, body[1].x, body[0].th, body[1].th, force[0], force[1], fallen, safe, nn_off, law, falls, trips);
    }
    return 0;
}
