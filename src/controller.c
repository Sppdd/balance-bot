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
    safety_monitor mon = SAFETY_INIT;
    long oppose[2] = {0};  /* ms the network has pushed against the hand-designed law, per axis */
    uint64_t last_seq = 0, gap_at = 0;  /* the last sample, and when one was last missed */
    double ref[2] = {0}, target[2] = {0};  /* per axis: the moving reference and its target */
    int have_ref = 0;
    double ns_per_cycle = 1e9 / (double)SYSPAGE_ENTRY(qtime)->cycles_per_sec;

    for (;;) {
        imu_sample s;
        if (read(fd, &s, sizeof s) != (ssize_t)sizeof s) { perror("controller: read " IMU_PATH); return 1; }
        motor_cmd cmd = { .type = MOTOR_CMD, .seq = s.seq };
        uint64_t t0 = ClockCycles();
        if (last_seq && s.seq != last_seq + 1) gap_at = s.seq;
        last_seq = s.seq;
        bot_state est[2];
        double nn[2];
        for (int a = 0; a < 2; a++) {  /* the same law on each axis (see physics.h) */
            /* Anchor the reference to the robot when it starts, or when they are far apart (the
             * robot was stood up again, or this controller was restarted): the laws are trained
             * for errors of well under a metre, not a jump to a target across the floor. */
            if (!have_ref || fabs(s.axis[a].x - ref[a]) > 0.5) { ref[a] = s.axis[a].x; if (!have_ref) target[a] = s.axis[a].x; }
            double v = bot_ref_step(&ref[a], target[a]);
            est[a] = (bot_state){ s.axis[a].x - ref[a], s.axis[a].xd - v, s.axis[a].th, s.axis[a].thd };
            cmd.force[a] = bot_control(&est[a]);
            nn[a] = law == LAW_STATE_FEEDBACK ? 0 : law == LAW_NEURAL_FAULTY ? -bot_policy(&est[a]) : bot_policy(&est[a]);
        }
        if (law != LAW_STATE_FEEDBACK) {  /* a network drives, unless the monitor says otherwise */
            int ok = isfinite(nn[0]) && isfinite(nn[1]);
            int opp0 = safety_opposing(&oppose[0], nn[0], cmd.force[0]);
            int opp1 = safety_opposing(&oppose[1], nn[1], cmd.force[1]);
            int counted = !gap_at || s.seq - gap_at > 1000;  /* every sample for the last second */
            double ahead = hypot(s.axis[0].th + SAFE_AHEAD * s.axis[0].thd, s.axis[1].th + SAFE_AHEAD * s.axis[1].thd);
            if (!safety_step(&mon, ahead, hypot(s.axis[0].th, s.axis[1].th), hypot(s.axis[0].thd, s.axis[1].thd),
                             ok, counted && (opp0 || opp1))) {
                cmd.force[0] = nn[0];
                cmd.force[1] = nn[1];
            }
            cmd.flags = (mon.active ? SAFE_FLAG_ACTIVE : 0) | (mon.disabled ? SAFE_FLAG_DISABLED : 0);
        }
        have_ref = 1;
        cmd.compute_ns = (uint32_t)((double)(ClockCycles() - t0) * ns_per_cycle);
        motor_reply reply;
        if (MsgSend(send_coid, &cmd, sizeof cmd, &reply, sizeof reply) == -1) { perror("controller: MsgSend"); return 1; }
        if (reply.priority != prio && reply.priority > 0) {
            prio = reply.priority;
            pthread_setschedprio(pthread_self(), prio);
        }
        if (reply.law != law && reply.law != LAW_STATE_FEEDBACK) mon = (safety_monitor)SAFETY_INIT;  /* the operator chose a network: a fresh start */
        law = reply.law;
        target[0] = reply.target[0];
        target[1] = reply.target[1];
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
