/* What the plant, the controller and the AI load agree on. */
#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>
#include <sys/iomsg.h>

#define PLANT_NAME "balance-bot/plant"  /* name_attach(): the controller sends motor commands here */
#define IMU_PATH   "/dev/imu"           /* the plant's resource manager: read() one tilt sample */
#define HTTP_PORT  8790                 /* forward this target port to the host to see the dashboard */
#define AI_MODEL   "/dev/shmem/qwen.gguf"       /* llmload's default model (RAM: the image disk is small) */
#define AI_SHM     "/balance-bot-ai"            /* shared memory: llmload's status for the dashboard */

/* Priorities, 1-255, highest ready thread runs. Ordinary programs and sshd run at 10. */
#define PRIO_PHYSICS     60  /* the world itself must never stall */
#define PRIO_SUPERVISOR  55  /* restarts a dead controller at once */
#define PRIO_CTRL_HIGH   40  /* correct: the balance loop outranks everything it competes with */
#define PRIO_HTTP        12  /* the dashboard */
#define PRIO_AI_LOAD      9  /* the AI job (llmload, or aiload without a model): below normal programs */
#define PRIO_CTRL_LOW     8  /* the mistake: one step below the AI job */
#define PRIO_MOTOR_FIXED  5  /* the motor service when priority inheritance is turned off */

/* read(/dev/imu) returns one of these, blocking until the next physics step. */
typedef struct {
    uint64_t seq;            /* physics step number */
    struct { double x, xd, th, thd; } axis[2];  /* per axis (x right, y forward): position m,
                                                    speed m/s, tilt rad, tilt rate rad/s */
} imu_sample;

#define MOTOR_CMD (_IO_MAX + 1)  /* a private message type, above the resource manager range */

typedef struct {
    uint16_t type;   /* MOTOR_CMD */
    uint16_t flags;  /* SAFE_* below: what the safety monitor is doing */
    uint32_t compute_ns;  /* how long the controller took to compute the force */
    uint64_t seq;    /* the sample this command answers */
    double force[2]; /* N, per axis: the ball drive pushes in x and in y */
} motor_cmd;

typedef struct {
    int32_t priority;  /* the priority the plant wants the controller to run at */
    int32_t pid;       /* the plant's process ID, for ConnectAttach() to chid */
    int32_t chid;      /* where to send the next command: 0 = PLANT_NAME (priority inheritance),
                          else the plant's _NTO_CHF_FIXED_PRIORITY channel */
    int32_t law;       /* which balance law to use: a LAW_* below */
    double target[2];  /* m: where the robot should be, each axis clamped to +-BOT_TARGET_MAX */
} motor_reply;

#define LAW_STATE_FEEDBACK 0  /* hand-designed full state feedback, physics.h bot_control() */
#define LAW_NEURAL         1  /* the trained neural network, policy.h bot_policy() */
#define LAW_NEURAL_FAULTY  2  /* fault injection: the network with its output inverted, as a bad
                                 model update would be; the safety monitor must catch it */

#define SAFE_FLAG_ACTIVE   1  /* the hand-designed law has taken over from the network */
#define SAFE_FLAG_DISABLED 2  /* the network tripped the monitor too often: switch it off */

/* llmload's status in shared memory. seq is odd while llmload writes; a reader copies the
 * struct and keeps the copy only if seq was even and unchanged across it (a seqlock). */
typedef struct {
    uint32_t seq;            /* accessed with __atomic builtins */
    float tps;               /* tokens per second for the current answer */
    uint64_t tokens;         /* tokens generated since llmload started */
    char question[384];
    char answer[2048];

    /* Plant -> llmload: a command typed in the dashboard. The plant writes command and cmd_x,
     * then bumps cmd_seq (release); llmload reads cmd_seq (acquire), then the rest. */
    uint32_t cmd_seq;
    float cmd_xy[2];         /* m: where the robot was when the command was sent */
    char command[192];

    /* llmload -> plant: where the model wants the robot. target first, then target_seq. The
     * plant checks and clamps it: the model never drives the motor. */
    uint32_t target_seq;
    float target[2];

    /* Plant -> llmload: the robot's state, ten times a second, for the robot to talk about.
     * shortcut: no lock, so a read may mix two snapshots; fine for a spoken status line. */
    float live_xy[2], live_target[2], live_lean, live_upright;  /* m, m, rad, s */
    uint32_t live_missed, live_falls, live_fallen, live_safe;  /* live_safe: SAFE_FLAG_* */
} ai_status;

#endif
