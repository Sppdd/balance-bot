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

#ifndef POLICY_NO_WEIGHTS
#include "policy_weights.h"
static inline double bot_policy(const bot_state *s) { return policy_eval(POLICY_W, s); }
#endif

#endif
