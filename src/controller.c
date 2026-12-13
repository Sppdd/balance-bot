/* controller: the balance loop. Blocks on read(/dev/imu) until the plant publishes a sample,
 * computes the motor force and sends it with MsgSend. The reply says which priority to run at
 * and which channel to use next: the named one (priority inheritance) or the plant's
 * fixed-priority one, so the dashboard can show what each choice costs. */
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <unistd.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>
#include <sys/syspage.h>
#include "physics.h"
#include "policy.h"
#include "protocol.h"

int main(void) {
    int prio = PRIO_CTRL_HIGH;
    struct sched_param param = { .sched_priority = prio };
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &param);

    int fd = -1, coid = -1;
    for (int i = 0; i < 100 && (fd == -1 || coid == -1); i++) {  /* the plant may still be starting */
        if (fd == -1) fd = open(IMU_PATH, O_RDONLY);
        if (coid == -1) coid = name_open(PLANT_NAME, 0);
        if (fd == -1 || coid == -1) usleep(10000);
    }
    if (fd == -1 || coid == -1) { perror("controller: cannot reach the plant"); return 1; }
    int chid = 0, fixed_coid = -1, send_coid = coid;  /* chid 0: the named channel */
    int law = LAW_NEURAL;
    double ref = 0, target = 0;  /* the moving reference and the target it heads for */
    int have_ref = 0;
    double ns_per_cycle = 1e9 / (double)SYSPAGE_ENTRY(qtime)->cycles_per_sec;

    for (;;) {
        imu_sample s;
        if (read(fd, &s, sizeof s) != (ssize_t)sizeof s) { perror("controller: read " IMU_PATH); return 1; }
        /* Anchor the reference to the robot when it starts, or when they are far apart (the
         * robot was stood up again, or this controller was restarted): the laws are trained
         * for errors of well under a metre, not a jump to a target across the track. */
        if (!have_ref || fabs(s.x - ref) > 0.5) { ref = s.x; if (!have_ref) target = s.x; have_ref = 1; }
        double v = bot_ref_step(&ref, target);
        bot_state est = { s.x - ref, s.xd - v, s.th, s.thd };
        uint64_t t0 = ClockCycles();
        double force = law == LAW_NEURAL ? bot_policy(&est) : bot_control(&est);
        uint32_t ns = (uint32_t)((double)(ClockCycles() - t0) * ns_per_cycle);
        motor_cmd cmd = { .type = MOTOR_CMD, .compute_ns = ns, .seq = s.seq, .force = force };
        motor_reply reply;
        if (MsgSend(send_coid, &cmd, sizeof cmd, &reply, sizeof reply) == -1) { perror("controller: MsgSend"); return 1; }
        if (reply.priority != prio && reply.priority > 0) {
            prio = reply.priority;
            pthread_setschedprio(pthread_self(), prio);
        }
        law = reply.law;
        target = reply.target;
        if (reply.chid != chid) {  /* the plant moved the motor service to another channel */
            if (reply.chid && fixed_coid == -1)
                fixed_coid = ConnectAttach(0, reply.pid, reply.chid, _NTO_SIDE_CHANNEL, 0);
            if (!reply.chid || fixed_coid != -1) {
                chid = reply.chid;
                send_coid = chid ? fixed_coid : coid;
            }
        }
    }
}
