/* plant: the simulated balancing robot and the services around it.
 *
 *   physics    (prio 60)  a 1 kHz timer pulse steps the body and publishes a tilt sample
 *   /dev/imu   resource manager: read() blocks until the next sample, like a data-ready IMU
 *   motor      name_attach() channel: the controller's MsgSend carries the force; the reply
 *              tells a freshly started controller which priority to run at (the dashboard
 *              changes a running one directly with SchedSet)
 *   motor_fixed  the same service on a _NTO_CHF_FIXED_PRIORITY channel at prio 5: what
 *              happens when the service a critical task depends on does not inherit its priority
 *   supervisor (prio 55)  spawns ./controller and restarts it the moment it dies
 *   http       (prio 12)  the dashboard and its controls on port 8790
 */
#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <spawn.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <sys/mman.h>
#include <sys/neutrino.h>
#include <sys/syspage.h>
#include <sys/iofunc.h>
#include <sys/dispatch.h>
#include "physics.h"
#include "protocol.h"

extern char **environ;

#define PULSE_TICK      _PULSE_CODE_MINAVAIL
#define MAX_READERS     8
#define WATCHDOG_STEPS  3      /* no fresh command for 3 ms: motor off, as a real drive would */
#define RESET_STEPS     2000   /* a fallen robot is stood up again after 2 s */
#define NOISE           0.005  /* rad/s random tilt-rate kick per step: floor bumps, wind */
#define SENSOR_NOISE    0.001  /* rad of IMU noise */
#define SHOVE           1.5    /* rad/s added by a shove */
#define WINDOW          100    /* physics steps per chart point (100 ms) */

/* Everything below is shared between threads and guarded by mtx (priority-inheriting). */
static pthread_mutex_t mtx = PTHREAD_MUTEX_INITIALIZER;
static bot_state body[2];             /* axis 0: x (right), axis 1: y (forward); see physics.h */
static uint32_t seed = 12345;
static double force[2], pending_shove[2], cps;
static uint64_t seq, last_cmd_seq, published_at, fallen_since, upright_since;
static int fallen, want_prio = PRIO_CTRL_HIGH;
static int law = LAW_NEURAL;          /* the balance law the dashboard chose */
static int safe_active, nn_off;       /* the controller's safety monitor: took over; switched the network off */
static unsigned safe_trips;
static double target[2];              /* m: where the robot should go (dashboard or language model) */
static ai_status *ai;                 /* shared with llmload: its status, commands and targets */
static uint32_t ai_target_seen;
static double win_inf_max, win_inf_sum; /* the controller's compute time, this window (µs) */
static double last_inf_max = -1, last_inf_avg = -1;
static int inherit = 1;               /* 0: motor commands go to the fixed-priority channel */
static int fixed_chid;
static pthread_t fixed_tid;
static int readers[MAX_READERS], nreaders;  /* rcvids of read()s waiting for the next sample */
static pid_t ctrl_pid, load_pid;
static int load_llm;  /* the running AI job is llmload, not aiload */
static uint64_t ctrl_died_at;
static int awaiting_restart;
static unsigned restarts, falls;
static double last_restart_ms = -1;
static uint64_t on_time, missed;
static double win_lat_max, win_lat_sum;
static unsigned win_n, win_miss;
static struct { uint64_t id; double lat_max, lat_avg; unsigned miss; } last_win;

static void stand_up_locked(void) {
    body[0] = (bot_state){ .th = 0.02 * bot_noise(&seed) };
    body[1] = (bot_state){ .th = 0.02 * bot_noise(&seed) };
    fallen = 0;
    upright_since = seq;
}

/* The trust boundary for targets: from the dashboard or from the language model alike. */
static void set_target_locked(double x, double y) {
    if (!isfinite(x) || !isfinite(y)) return;
    target[0] = x > BOT_TARGET_MAX ? BOT_TARGET_MAX : x < -BOT_TARGET_MAX ? -BOT_TARGET_MAX : x;
    target[1] = y > BOT_TARGET_MAX ? BOT_TARGET_MAX : y < -BOT_TARGET_MAX ? -BOT_TARGET_MAX : y;
}

/* One physics step: called by the physics thread on every timer pulse, with mtx held. */
static void step_locked(void) {
    if (ai) {  /* a new target from llmload: one atomic load per step, no system call */
        uint32_t ts = __atomic_load_n(&ai->target_seq, __ATOMIC_ACQUIRE);
        if (ts != ai_target_seen) { ai_target_seen = ts; set_target_locked(ai->target[0], ai->target[1]); }
    }
    /* The command answering the previous sample had to arrive before this step. */
    if (seq) {
        if (last_cmd_seq == seq) on_time++;
        else { missed++; win_miss++; }
    }
    if (seq - last_cmd_seq > WATCHDOG_STEPS) force[0] = force[1] = 0;

    if (fallen) {
        if (seq - fallen_since >= RESET_STEPS) stand_up_locked();
    } else {
        for (int a = 0; a < 2; a++) {
            body[a].thd += NOISE * bot_noise(&seed) + pending_shove[a];
            pending_shove[a] = 0;
            bot_step(&body[a], force[a], BOT_DT);
        }
        if (bot_fallen2(body)) { fallen = 1; fallen_since = seq; falls++; }
    }

    seq++;
    if (ai && seq % 100 == 0) {
        ai->live_xy[0] = (float)body[0].x;
        ai->live_xy[1] = (float)body[1].x;
        ai->live_target[0] = (float)target[0];
        ai->live_target[1] = (float)target[1];
        ai->live_lean = (float)hypot(body[0].th, body[1].th);
        ai->live_upright = fallen ? 0.0f : (float)((seq - upright_since) * BOT_DT);
        ai->live_missed = (uint32_t)missed;
        ai->live_falls = falls;
        ai->live_fallen = fallen;
        ai->live_safe = safe_active | nn_off << 1;
    }
    imu_sample s = { .seq = seq };
    for (int a = 0; a < 2; a++) {
        s.axis[a].x = body[a].x;
        s.axis[a].xd = body[a].xd;
        s.axis[a].th = body[a].th + SENSOR_NOISE * bot_noise(&seed);
        s.axis[a].thd = body[a].thd;
    }
    published_at = ClockCycles();
    for (int i = 0; i < nreaders; i++)  /* unblock every waiting read() with the new sample */
        MsgReply(readers[i], sizeof s, &s, sizeof s);
    nreaders = 0;

    if (seq % WINDOW == 0) {
        last_win.id = seq / WINDOW;
        last_win.lat_max = win_lat_max;
        last_win.lat_avg = win_n ? win_lat_sum / win_n : -1;
        last_win.miss = win_miss;
        last_inf_max = win_n ? win_inf_max : -1;
        last_inf_avg = win_n ? win_inf_sum / win_n : -1;
        win_inf_max = win_inf_sum = 0;
        win_lat_max = win_lat_sum = 0;
        win_n = win_miss = 0;
    }
}

static void *physics(void *unused) {
    int chid = ChannelCreate(_NTO_CHF_PRIVATE);
    int coid = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);
    struct sigevent ev;
    SIGEV_PULSE_INIT(&ev, coid, PRIO_PHYSICS, PULSE_TICK, 0);
    timer_t timer;
    if (chid == -1 || coid == -1 || timer_create(CLOCK_MONOTONIC, &ev, &timer) == -1) {
        perror("plant: physics timer");
        exit(1);
    }
    struct itimerspec period = { .it_value = { 0, 1000000 }, .it_interval = { 0, 1000000 } };
    timer_settime(timer, 0, &period, NULL);
    for (;;) {
        struct _pulse pulse;
        if (MsgReceivePulse(chid, &pulse, sizeof pulse, NULL) == -1 || pulse.code != PULSE_TICK) continue;
        pthread_mutex_lock(&mtx);
        step_locked();
        pthread_mutex_unlock(&mtx);
    }
}

/* /dev/imu: every read() waits for the next physics step. The reply comes from step_locked(). */
static int imu_read(resmgr_context_t *ctp, io_read_t *msg, iofunc_ocb_t *ocb) {
    int status = iofunc_read_verify(ctp, msg, ocb, NULL);
    if (status != EOK) return status;
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE) return ENOSYS;
    if (msg->i.nbytes < sizeof(imu_sample)) return EINVAL;
    pthread_mutex_lock(&mtx);
    if (nreaders == MAX_READERS) { pthread_mutex_unlock(&mtx); return EBUSY; }
    readers[nreaders++] = ctp->rcvid;
    pthread_mutex_unlock(&mtx);
    return _RESMGR_NOREPLY;
}

/* Applies one motor command and replies. The reply tells the controller its priority and which
 * channel to send the next command to. */
static void handle_motor_cmd(int rcvid, const motor_cmd *cmd, const struct _msg_info *info) {
    uint64_t now = ClockCycles();
    motor_reply reply = { .pid = getpid() };
    pthread_mutex_lock(&mtx);
    if (cmd->seq == seq && last_cmd_seq != seq) {  /* on time: answers the latest sample */
        force[0] = bot_clamp(cmd->force[0]);  /* a late command was computed from stale data: drop it */
        force[1] = bot_clamp(cmd->force[1]);
        double us = (double)(now - published_at) / cps * 1e6;
        if (us > win_lat_max) win_lat_max = us;
        win_lat_sum += us;
        win_n++;
        double inf = cmd->compute_ns / 1000.0;
        if (inf > win_inf_max) win_inf_max = inf;
        win_inf_sum += inf;
        last_cmd_seq = seq;
        if (awaiting_restart && info->pid == ctrl_pid) {
            last_restart_ms = (double)(now - ctrl_died_at) / cps * 1e3;
            awaiting_restart = 0;
        }
    }
    int active = cmd->flags & SAFE_FLAG_ACTIVE;
    if (active && !safe_active) safe_trips++;
    safe_active = active;
    if ((cmd->flags & SAFE_FLAG_DISABLED) && law != LAW_STATE_FEEDBACK) { law = LAW_STATE_FEEDBACK; nn_off = 1; }
    reply.priority = want_prio;
    reply.law = law;
    reply.target[0] = target[0];
    reply.target[1] = target[1];
    reply.chid = inherit ? 0 : fixed_chid;
    pthread_mutex_unlock(&mtx);
    MsgReply(rcvid, EOK, &reply, sizeof reply);
}

/* The motor service, normal QNX behaviour: this thread receives at the sender's priority
 * (priority inheritance), so it is exactly as urgent as the controller that called it. */
static void *motor(void *arg) {
    name_attach_t *att = arg;
    for (;;) {
        union { uint16_t type; struct _pulse pulse; motor_cmd cmd; } msg;
        struct _msg_info info;
        int rcvid = MsgReceive(att->chid, &msg, sizeof msg, &info);
        if (rcvid == -1) continue;
        if (rcvid == 0) {
            if (msg.pulse.code == _PULSE_CODE_DISCONNECT) ConnectDetach(msg.pulse.scoid);
            continue;
        }
        if (msg.type == _IO_CONNECT) { MsgReply(rcvid, EOK, NULL, 0); continue; }
        if (msg.type != MOTOR_CMD) { MsgError(rcvid, ENOSYS); continue; }
        handle_motor_cmd(rcvid, &msg.cmd, &info);
    }
    return NULL;
}

/* The same service on a channel created with _NTO_CHF_FIXED_PRIORITY: this thread keeps its
 * own priority (PRIO_MOTOR_FIXED, below the AI job) whoever sends to it. The dashboard's
 * "priority inheritance off" points the controller here. */
static void *motor_fixed(void *unused) {
    fixed_tid = pthread_self();
    for (;;) {
        motor_cmd msg;
        struct _msg_info info;
        int rcvid = MsgReceive(fixed_chid, &msg, sizeof msg, &info);
        if (rcvid <= 0) continue;
        if (msg.type != MOTOR_CMD) { MsgError(rcvid, ENOSYS); continue; }
        handle_motor_cmd(rcvid, &msg, &info);
        pthread_setschedprio(pthread_self(), PRIO_MOTOR_FIXED);  /* undo a rescue boost, if any */
    }
    return NULL;
}

static pid_t start_program(const char *path, char *const argv[]) {
    pid_t pid;
    int e = posix_spawn(&pid, path, NULL, NULL, argv, environ);
    if (e) { fprintf(stderr, "plant: cannot start %s: %s\n", path, strerror(e)); return -1; }
    return pid;
}

static void *supervisor(void *unused) {
    char *argv[] = { "controller", NULL };
    for (;;) {
        uint64_t started = ClockCycles();
        pid_t pid = start_program("./controller", argv);
        if (pid == -1) { sleep(1); continue; }
        pthread_mutex_lock(&mtx);
        ctrl_pid = pid;
        pthread_mutex_unlock(&mtx);

        int status;
        while (waitpid(pid, &status, 0) == -1 && errno == EINTR) {}

        uint64_t now = ClockCycles();
        pthread_mutex_lock(&mtx);
        ctrl_pid = 0;
        ctrl_died_at = now;
        awaiting_restart = 1;
        restarts++;
        pthread_mutex_unlock(&mtx);
        if ((double)(now - started) / cps < 0.05) usleep(200000);  /* crash loop: don't spin */
    }
    return NULL;
}

/* ---- dashboard ---- */

static void send_all(int fd, const char *buf, size_t len) {
    while (len) {
        ssize_t n = send(fd, buf, len, 0);
        if (n <= 0) return;
        buf += n;
        len -= (size_t)n;
    }
}

static void respond(int fd, const char *status, const char *type, const char *body, size_t len) {
    char head[256];
    int n = snprintf(head, sizeof head, "HTTP/1.1 %s\r\nContent-Type: %s\r\nContent-Length: %zu\r\n"
                     "Cache-Control: no-store\r\nConnection: close\r\n\r\n", status, type, len);
    send_all(fd, head, (size_t)n);
    send_all(fd, body, len);
}

static void send_file(int fd, const char *path) {
    static char buf[256 * 1024];
    FILE *f = fopen(path, "rb");
    if (!f) { respond(fd, "404 Not Found", "text/plain", "dashboard.html missing\n", 23); return; }
    size_t n = fread(buf, 1, sizeof buf, f);
    fclose(f);
    respond(fd, "200 OK", "text/html; charset=utf-8", buf, n);
}

static void send_state(int fd) {
    char js[1024];
    pthread_mutex_lock(&mtx);
    int n = snprintf(js, sizeof js,
        "{\"t\":%.3f,\"x\":%.4f,\"y\":%.4f,\"th\":%.4f,\"thy\":%.4f,\"force\":%.2f,\"fy\":%.2f,"
        "\"fallen\":%d,\"prio\":%d,"
        "\"ctrl\":%d,\"load\":%d,\"ncpu\":%d,\"w\":%llu,\"wlat\":%.1f,\"wavg\":%.1f,\"wmiss\":%u,"
        "\"on_time\":%llu,\"missed\":%llu,\"restarts\":%u,\"restart_ms\":%.2f,\"falls\":%u,"
        "\"upright\":%.1f,\"inherit\":%d,\"llm\":%d,\"law\":%d,\"inf_max\":%.2f,\"inf_avg\":%.2f,"
        "\"target\":%.2f,\"ty\":%.2f,\"safe\":%d,\"trips\":%u,\"nn_off\":%d}",
        seq * BOT_DT, body[0].x, body[1].x, body[0].th, body[1].th, force[0], force[1], fallen, want_prio,
        (int)ctrl_pid, load_pid != 0, (int)_syspage_ptr->num_cpu,
        (unsigned long long)last_win.id, last_win.lat_max, last_win.lat_avg, last_win.miss,
        (unsigned long long)on_time, (unsigned long long)missed, restarts, last_restart_ms, falls,
        fallen ? 0.0 : (seq - upright_since) * BOT_DT, inherit, load_pid && load_llm, law, last_inf_max, last_inf_avg, target[0], target[1],
        safe_active, safe_trips, nn_off);
    pthread_mutex_unlock(&mtx);
    respond(fd, "200 OK", "application/json", js, (size_t)n);
}

/* llmload's status as text: "tokens/s tokens", the question, then the answer so far. */
static void send_ai(int fd) {
    ai_status *st = ai;
    static char buf[sizeof(ai_status) + 64];
    size_t n = 0;
    for (int tries = 0; st && load_pid && load_llm && tries < 10; tries++) {
        static ai_status copy;
        uint32_t s1 = __atomic_load_n(&st->seq, __ATOMIC_ACQUIRE);
        memcpy(&copy, st, sizeof copy);
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        if ((s1 & 1) || s1 != __atomic_load_n(&st->seq, __ATOMIC_RELAXED)) continue;
        copy.question[sizeof copy.question - 1] = copy.answer[sizeof copy.answer - 1] = 0;
        n = (size_t)snprintf(buf, sizeof buf, "%.1f %llu\n%s\n%s", copy.tps,
                             (unsigned long long)copy.tokens, copy.question, copy.answer);
        if (n >= sizeof buf) n = sizeof buf - 1;
        break;
    }
    respond(fd, "200 OK", "text/plain; charset=utf-8", buf, n);
}

static void command(const char *q) {
    if (!strcmp(q, "a=load_on")) {
        if (!load_pid) {
            /* A real language model if it is here, else the synthetic stand-in. */
            load_llm = access("./llmload", X_OK) == 0 && access(AI_MODEL, R_OK) == 0;
            char *llm[] = { "llmload", AI_MODEL, NULL }, *syn[] = { "aiload", NULL };
            pid_t p = load_llm ? start_program("./llmload", llm) : start_program("./aiload", syn);
            if (p > 0) load_pid = p;
        }
        return;
    }
    if (!strcmp(q, "a=load_off")) {
        if (load_pid) { kill(load_pid, SIGKILL); waitpid(load_pid, NULL, 0); load_pid = 0; }
        return;
    }
    pthread_mutex_lock(&mtx);
    if (!strcmp(q, "a=shove_left")) pending_shove[0] -= SHOVE;
    else if (!strcmp(q, "a=shove_right")) pending_shove[0] += SHOVE;
    else if (!strcmp(q, "a=shove_fwd")) pending_shove[1] += SHOVE;
    else if (!strcmp(q, "a=shove_back")) pending_shove[1] -= SHOVE;
    else if (!strcmp(q, "a=prio_high") || !strcmp(q, "a=prio_low")) {
        want_prio = q[7] == 'h' ? PRIO_CTRL_HIGH : PRIO_CTRL_LOW;
        /* Set it from here: a starved controller never runs to read the new priority itself. */
        struct sched_param param = { .sched_priority = want_prio };
        if (ctrl_pid) SchedSet(ctrl_pid, 1, SCHED_NOCHANGE, &param);
    }
    else if (!strcmp(q, "a=kill") && ctrl_pid) kill(ctrl_pid, SIGKILL);
    else if (!strcmp(q, "a=inherit_off")) inherit = 0;
    else if (!strcmp(q, "a=inherit_on")) {
        inherit = 1;
        /* A command may be stuck in the fixed channel behind the AI job. Lift the fixed thread
         * once so it replies and the reply sends the controller back; it drops to 5 after. */
        struct sched_param param = { .sched_priority = PRIO_CTRL_HIGH };
        if (fixed_tid) SchedSet(0, fixed_tid, SCHED_NOCHANGE, &param);
    }
    else if (!strcmp(q, "a=reset")) stand_up_locked();
    else if (!strcmp(q, "a=law_nn")) { law = LAW_NEURAL; nn_off = 0; }
    else if (!strcmp(q, "a=law_bad")) { law = LAW_NEURAL_FAULTY; nn_off = 0; }
    else if (!strcmp(q, "a=law_sf")) law = LAW_STATE_FEEDBACK;
    else if (!strncmp(q, "a=goto&x=", 9)) {  /* a=goto&x=<m>&y=<m> */
        char *end;
        double x = strtod(q + 9, &end);
        set_target_locked(x, !strncmp(end, "&y=", 3) ? strtod(end + 3, NULL) : target[1]);
    }
    else if (!strncmp(q, "a=say&t=", 8) && ai && load_pid && load_llm) {
        /* URL-decode the command for llmload, keeping printable ASCII only: it goes into a prompt. */
        char *o = ai->command, *end = ai->command + sizeof ai->command - 1;
        for (const char *p = q + 8; *p && o < end; p++) {
            int c = (unsigned char)*p;
            if (c == '+') c = ' ';
            else if (c == '%' && isxdigit((unsigned char)p[1]) && isxdigit((unsigned char)p[2])) {
                char hex[3] = { p[1], p[2], 0 };
                c = (int)strtol(hex, NULL, 16);
                p += 2;
            }
            if (c >= 32 && c < 127) *o++ = (char)c;
        }
        *o = 0;
        ai->cmd_xy[0] = (float)body[0].x;
        ai->cmd_xy[1] = (float)body[1].x;
        __atomic_store_n(&ai->cmd_seq, ai->cmd_seq + 1, __ATOMIC_RELEASE);
    }
    pthread_mutex_unlock(&mtx);
}

static void *http(void *unused) {
    /* CLOEXEC: programs the plant spawns (controller, AI job) must not keep the port open. */
    int ls = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0), one = 1;
    setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    struct sockaddr_in addr = { .sin_family = AF_INET, .sin_port = htons(HTTP_PORT),
                                .sin_addr.s_addr = htonl(INADDR_ANY) };
    if (ls == -1 || bind(ls, (struct sockaddr *)&addr, sizeof addr) == -1 || listen(ls, 8) == -1) {
        perror("plant: dashboard port");
        return NULL;
    }
    for (;;) {
        int fd = accept4(ls, NULL, NULL, SOCK_CLOEXEC);
        if (fd == -1) continue;
        struct timeval tv = { 1, 0 };
        setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
        char req[1024], path[256];
        ssize_t n = recv(fd, req, sizeof req - 1, 0);
        if (n > 0) {
            req[n] = 0;
            if (sscanf(req, "GET %255s", path) != 1) respond(fd, "405 Method Not Allowed", "text/plain", "", 0);
            else if (!strcmp(path, "/")) send_file(fd, "dashboard.html");
            else if (!strcmp(path, "/state")) send_state(fd);
            else if (!strcmp(path, "/ai")) send_ai(fd);
            else if (!strncmp(path, "/cmd?", 5)) { command(path + 5); send_state(fd); }
            else respond(fd, "404 Not Found", "text/plain", "", 0);
        }
        close(fd);
    }
}

static void start(void *(*fn)(void *), int prio, void *arg) {
    pthread_attr_t attr;
    struct sched_param param = { .sched_priority = prio };
    pthread_attr_init(&attr);
    pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&attr, SCHED_FIFO);
    pthread_attr_setschedparam(&attr, &param);
    pthread_t t;
    int e = pthread_create(&t, &attr, fn, arg);
    if (e) { fprintf(stderr, "plant: pthread_create: %s\n", strerror(e)); exit(1); }
}

int main(void) {
    cps = (double)SYSPAGE_ENTRY(qtime)->cycles_per_sec;
    signal(SIGPIPE, SIG_IGN);
    stand_up_locked();

    /* Shared memory for llmload, created here so the physics thread never makes a system call
     * for it. It outlives the plant in /dev/shmem: an old target there is not a new one. */
    int sfd = shm_open(AI_SHM, O_RDWR | O_CREAT, 0644);
    if (sfd != -1 && ftruncate(sfd, sizeof(ai_status)) == 0) {
        void *p = mmap(NULL, sizeof(ai_status), PROT_READ | PROT_WRITE, MAP_SHARED, sfd, 0);
        if (p != MAP_FAILED) { ai = p; ai_target_seen = __atomic_load_n(&ai->target_seq, __ATOMIC_ACQUIRE); }
    }
    if (sfd != -1) close(sfd);
    if (!ai) perror("plant: shared memory for the AI job");

    name_attach_t *att = name_attach(NULL, PLANT_NAME, 0);
    if (!att) { perror("plant: name_attach"); return 1; }

    dispatch_t *dpp = dispatch_create();
    resmgr_attr_t rattr = { .nparts_max = 1, .msg_max_size = 2048 };
    resmgr_connect_funcs_t connect_funcs;
    resmgr_io_funcs_t io_funcs;
    iofunc_attr_t imu_attr;
    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &connect_funcs, _RESMGR_IO_NFUNCS, &io_funcs);
    io_funcs.read = imu_read;
    iofunc_attr_init(&imu_attr, S_IFCHR | 0444, NULL, NULL);
    if (!dpp || resmgr_attach(dpp, &rattr, IMU_PATH, _FTYPE_ANY, 0, &connect_funcs, &io_funcs, &imu_attr) == -1) {
        perror("plant: resmgr_attach " IMU_PATH);
        return 1;
    }

    start(physics, PRIO_PHYSICS, NULL);
    fixed_chid = ChannelCreate(_NTO_CHF_FIXED_PRIORITY);
    if (fixed_chid == -1) { perror("plant: fixed-priority channel"); return 1; }

    start(motor, PRIO_CTRL_HIGH, att);
    start(motor_fixed, PRIO_MOTOR_FIXED, NULL);
    start(supervisor, PRIO_SUPERVISOR, NULL);
    start(http, PRIO_HTTP, NULL);
    printf("plant: robot running at 1 kHz, %s ready, dashboard on port %d\n", IMU_PATH, HTTP_PORT);
    fflush(stdout);

    dispatch_context_t *ctp = dispatch_context_alloc(dpp);
    for (;;) {
        if ((ctp = dispatch_block(ctp)) == NULL) { perror("plant: dispatch_block"); return 1; }
        dispatch_handler(ctp);
    }
}
