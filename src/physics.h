/* The robot's body and its balance law. Plain C so the same code runs in the QNX plant
 * and in the host test (tests/sim_test.c).
 *
 * The robot balances on a ball, so it can lean and roll in any direction on a square floor.
 * As in the usual design of ball-balancing robots (the decoupled planar model), each horizontal
 * axis is an independent inverted pendulum on a rolling base: axis 0 is x (right), axis 1 is y
 * (forward). Everything below works on one axis; the plant and the controller run it twice. */
#ifndef PHYSICS_H
#define PHYSICS_H

#include <math.h>
#include <stdint.h>

#define BOT_DT        0.001  /* s: one physics step per 1 ms timer pulse */
#define BOT_FMAX      25.0   /* N: motor force limit */
#define BOT_FALL_RAD  0.7    /* rad: past ~40 degrees the robot has fallen */
#define BOT_TRACK_M   2.4    /* m: the floor ends here */

/* Wheel base 1.0 kg, body 0.3 kg with its centre of mass 0.35 m up, gravity 9.81. */
#define BOT_M  1.0
#define BOT_m  0.3
#define BOT_l  0.35
#define BOT_g  9.81

typedef struct { double x, xd, th, thd; } bot_state;  /* position, speed, tilt, tilt rate */

/* xorshift32 in [-1, 1]: the same noise on QNX and on the host. */
static inline double bot_noise(uint32_t *seed) {
    uint32_t v = *seed;
    v ^= v << 13; v ^= v >> 17; v ^= v << 5;
    *seed = v;
    return (double)v / 2147483647.5 - 1.0;
}

static inline double bot_clamp(double f) {
    return f > BOT_FMAX ? BOT_FMAX : f < -BOT_FMAX ? -BOT_FMAX : f;
}

/* One semi-implicit Euler step of the nonlinear cart-pole (Barto, Sutton & Anderson 1983). */
static inline void bot_step(bot_state *s, double force, double dt) {
    double tot = BOT_M + BOT_m, st = sin(s->th), ct = cos(s->th);
    double tmp = (bot_clamp(force) + BOT_m * BOT_l * s->thd * s->thd * st) / tot;
    double thacc = (BOT_g * st - ct * tmp) / (BOT_l * (4.0 / 3.0 - BOT_m * ct * ct / tot));
    double xacc = tmp - BOT_m * BOT_l * thacc * ct / tot;
    s->xd += xacc * dt;   s->x += s->xd * dt;
    s->thd += thacc * dt; s->th += s->thd * dt;
}

static inline int bot_fallen(const bot_state *s) {
    return fabs(s->th) > BOT_FALL_RAD || fabs(s->x) > BOT_TRACK_M;
}

/* Both axes: off the floor, or leaning past the limit in any direction. */
static inline int bot_fallen2(const bot_state b[2]) {
    return bot_fallen(&b[0]) || bot_fallen(&b[1]) || hypot(b[0].th, b[1].th) > BOT_FALL_RAD;
}

/* The target position the robot may be sent to: the floor ends at BOT_TRACK_M. */
#define BOT_TARGET_MAX 1.8
#define BOT_REF_SPEED  0.4  /* m/s: how fast the reference moves toward a new target */

/* Moves the reference *ref one step toward target at BOT_REF_SPEED. Returns its speed, which the
 * controller subtracts from the robot's speed: both laws balance about (ref, ref speed). */
static inline double bot_ref_step(double *ref, double target) {
    double t = target > BOT_TARGET_MAX ? BOT_TARGET_MAX : target < -BOT_TARGET_MAX ? -BOT_TARGET_MAX : target;
    double d = t - *ref, max = BOT_REF_SPEED * BOT_DT;
    double v = d > max ? BOT_REF_SPEED : d < -max ? -BOT_REF_SPEED : d / BOT_DT;
    *ref += v * BOT_DT;
    return v;
}

/* Full state feedback. Gains place the linearised closed-loop poles at -2.5, -3.5, -9, -11. */
static inline double bot_control(const bot_state *s) {
    return bot_clamp(44.299 * s->x + 39.325 * s->xd + 147.68 * s->th + 31.395 * s->thd);
}

#endif
