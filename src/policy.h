/* The neural balance policy: a small multilayer perceptron, 4 inputs (the robot's state),
 * two hidden layers of 16 tanh units, 1 output (motor force). Trained by tools/train_policy.c.
 * A fixed number of multiply-adds and no allocation or branches on the data, so it takes the
 * same few microseconds every time: what a 1 ms control loop needs from its AI. */
#ifndef POLICY_H_INCLUDED
#define POLICY_H_INCLUDED

#include <math.h>
#include "physics.h"

#define POLICY_IN  4
#define POLICY_HID   16
#define POLICY_NPARAM (POLICY_IN * POLICY_HID + POLICY_HID + POLICY_HID * POLICY_HID + POLICY_HID + POLICY_HID + 1)

/* Weights laid out as W1[H][IN], b1[H], W2[H][H], b2[H], W3[H], b3. */
static inline double policy_eval(const double *w, const bot_state *s) {
    /* Scale each input to roughly [-1, 1] over the states the robot sees. */
    double in[POLICY_IN] = { s->x / 1.0, s->xd / 2.0, s->th / 0.3, s->thd / 2.0 };
    double h1[POLICY_HID], h2[POLICY_HID];
    const double *W1 = w, *b1 = W1 + POLICY_IN * POLICY_HID, *W2 = b1 + POLICY_HID,
                 *b2 = W2 + POLICY_HID * POLICY_HID, *W3 = b2 + POLICY_HID, *b3 = W3 + POLICY_HID;
    for (int j = 0; j < POLICY_HID; j++) {
        double a = b1[j];
        for (int i = 0; i < POLICY_IN; i++) a += W1[j * POLICY_IN + i] * in[i];
        h1[j] = tanh(a);
    }
    for (int j = 0; j < POLICY_HID; j++) {
        double a = b2[j];
        for (int i = 0; i < POLICY_HID; i++) a += W2[j * POLICY_HID + i] * h1[i];
        h2[j] = tanh(a);
    }
    double out = *b3;
    for (int i = 0; i < POLICY_HID; i++) out += W3[i] * h2[i];
    return BOT_FMAX * tanh(out);
}

/* The safety monitor (a simplex architecture): the network drives while the lean it is heading
 * for, 0.1 s ahead, stays under SAFE_LEAN; past it, or if the network's output is not a number,
 * the hand-designed law takes over at once, early enough to catch even a network pushing the
 * wrong way. It hands back after SAFE_CALM_MS of calm. A trip is the network's fault (blame)
 * only if it was pushing against the hand-designed law for SAFE_OPPOSE_MS, or output garbage,
 * and the controller had every sample: a hard shove trips it without blame, and so do missed
 * deadlines. SAFE_TRIPS blamed trips within SAFE_WINDOW_MS, or one output that is not a number,
 * switch the network off until the operator turns it on again. Thresholds from tests/sim_test.c: dashboard shoves never trip a
 * healthy network, hard shoves never blame it, an inverted one is blamed every time. */
#define SAFE_AHEAD      0.1    /* s */
#define SAFE_LEAN       0.40   /* rad, predicted total lean */
#define SAFE_OPPOSE_MS  20
#define SAFE_OPPOSE_N   4.0    /* N: how far apart the two forces must be to count as opposing */
#define SAFE_CALM_LEAN  0.05
#define SAFE_CALM_RATE  0.5    /* rad/s */
#define SAFE_CALM_MS    500
#define SAFE_TRIPS      3
#define SAFE_WINDOW_MS  10000

typedef struct { int active, disabled, strikes; long calm, since_trip; unsigned trips, blamed; } safety_monitor;
#define SAFETY_INIT { 0, 0, 0, 0, SAFE_WINDOW_MS, 0, 0 }

/* Is the network pushing against the hand-designed law? Call per axis per sample; *run counts ms. */
static inline int safety_opposing(long *run, double net, double backup) {
    *run = net * backup < 0 && fabs(net - backup) > SAFE_OPPOSE_N ? *run + 1 : 0;
    return *run >= SAFE_OPPOSE_MS;
}

/* Call once per sample while a network is selected. Returns 1 if the hand-designed law must drive. */
static inline int safety_step(safety_monitor *m, double lean_ahead, double lean, double rate,
                              int out_ok, int blame) {
    m->since_trip++;
    if (m->disabled) return 1;
    if (!m->active && (lean_ahead > SAFE_LEAN || !out_ok)) {
        m->active = 1;
        m->calm = 0;
        m->trips++;
        if (blame || !out_ok) {
            m->blamed++;
            m->strikes = m->since_trip < SAFE_WINDOW_MS ? m->strikes + 1 : 1;
            m->since_trip = 0;
            if (m->strikes >= SAFE_TRIPS || !out_ok) m->disabled = 1;  /* garbage out: a definite fault */
        }
    }
    if (m->active && !m->disabled) {
        m->calm = lean < SAFE_CALM_LEAN && rate < SAFE_CALM_RATE ? m->calm + 1 : 0;
        if (m->calm >= SAFE_CALM_MS) m->active = 0;
    }
    return m->active || m->disabled;
}

#ifndef POLICY_NO_WEIGHTS
#include "policy_weights.h"
static inline double bot_policy(const bot_state *s) { return policy_eval(POLICY_W, s); }
#endif

#endif
