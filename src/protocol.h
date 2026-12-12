/* What the plant, the controller and the AI load agree on. */
#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>
#include <sys/iomsg.h>

#define PLANT_NAME "balance-bot/plant"  /* name_attach(): the controller sends motor commands here */
#define IMU_PATH   "/dev/imu"           /* the plant's resource manager: read() one tilt sample */
#define HTTP_PORT  8790                 /* forward this target port to the host to see the dashboard */

/* Priorities, 1-255, highest ready thread runs. Ordinary programs and sshd run at 10. */
#define PRIO_PHYSICS     60  /* the world itself must never stall */
#define PRIO_SUPERVISOR  55  /* restarts a dead controller at once */
#define PRIO_CTRL_HIGH   40  /* correct: the balance loop outranks everything it competes with */
#define PRIO_HTTP        12  /* the dashboard */
#define PRIO_AI_LOAD      9  /* the "AI vision" job: below normal programs, so the shell stays usable */
#define PRIO_CTRL_LOW     8  /* the mistake: one step below the AI job */
#define PRIO_MOTOR_FIXED  5  /* the motor service when priority inheritance is turned off */

/* read(/dev/imu) returns one of these, blocking until the next physics step. */
typedef struct {
    uint64_t seq;            /* physics step number */
    double x, xd, th, thd;   /* position m, speed m/s, tilt rad, tilt rate rad/s */
} imu_sample;

#define MOTOR_CMD (_IO_MAX + 1)  /* a private message type, above the resource manager range */

typedef struct {
    uint16_t type;   /* MOTOR_CMD */
    uint16_t zero;
    uint32_t pad;
    uint64_t seq;    /* the sample this command answers */
    double force;    /* N */
} motor_cmd;

typedef struct {
    int32_t priority;  /* the priority the plant wants the controller to run at */
    int32_t pid;       /* the plant's process ID, for ConnectAttach() to chid */
    int32_t chid;      /* where to send the next command: 0 = PLANT_NAME (priority inheritance),
                          else the plant's _NTO_CHF_FIXED_PRIORITY channel */
} motor_reply;

#endif
