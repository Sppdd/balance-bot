# Balance Bot

**A self-balancing robot whose control loop runs on QNX 8.0, and a live dashboard that lets you
try to knock it over.** Shove it, flood every CPU with an "AI vision" workload, kill its
controller, give it the wrong priority, or turn off priority inheritance in the service it
depends on, and watch what holds and what doesn't.

![The controller runs at priority 40, above the AI job, yet the robot has fallen: priority inheritance is off and its motor service is stuck at priority 5](docs/dashboard-inheritance-off.jpg)

## Why

Robots, medical devices and vehicles are moving AI perception onto the same processor as the
control loops that keep them safe: one system-on-chip instead of a separate safety controller
and vision computer means less cost, weight and wiring. That only works if the control loop
still wins the CPU every millisecond, whatever the AI is doing. A balancing robot makes the
stakes visible: it falls within about 1.25 s if its control loop stops answering.

On QNX this is a design decision you can see and measure. The highest-priority ready thread
always runs. A crashed driver is just a process that can be restarted in under a millisecond.
And because services talk through message passing with priority inheritance, a critical task
is not held up by a less important service it depends on, the kind of priority inversion
behind the 1997 Mars Pathfinder resets. Balance Bot shows each of these guarantees, and what
breaks when one is removed, as a robot that stands or falls.

## What it shows

Measured on QNX 8.0 in a hardware-accelerated QEMU virtual machine (2 CPUs) on an Apple
Silicon Mac. Absolute numbers will differ on real hardware; the contrasts are what matter.

| Scenario | Result |
|---|---|
| Normal running | Balances; worst sample-to-motor response ~5 µs; no missed 1 ms deadlines |
| AI load saturating every CPU (priority 9) | Still balances; worst response 1–7 µs; no missed deadlines; survives a shove |
| Kill the controller (`SIGKILL`) | Supervisor restarts it in **0.89 ms**; one deadline missed; the robot doesn't wobble |
| Demote the controller to priority 8, below the AI job | 100% of deadlines missed, the motor watchdog cuts power, the robot falls |
| Restore priority 40 while the AI load still runs | The robot stands up again and balances |
| Turn off priority inheritance (motor service on a fixed-priority channel at 5), no load | Still balances; worst response ~55 µs |
| Same, then start the AI load. The controller stays at priority 40 | 100% of deadlines missed: every motor command waits behind the AI job, and the robot falls |
| Turn priority inheritance back on, AI load still running | The robot recovers; worst response ~5 µs |

## How it works

```
                QNX 8.0 target                                      Mac
 ┌─────────────────────────────────────────────────────┐
 │ plant                                               │
 │   physics thread (prio 60) ◀── 1 kHz timer pulse    │
 │        │ publishes a tilt sample every step         │
 │        ▼                                            │
 │   /dev/imu  (resource manager) ── read() ──┐        │
 │   motor channel (name_attach) ◀─ MsgSend ──┤        │
 │   motor_fixed (prio 5, fixed) ◀─ MsgSend ──┤        │   (priority inheritance off:
 │   supervisor (prio 55): spawn + restart    │        │    _NTO_CHF_FIXED_PRIORITY)
 │   http (prio 12) :8790 ──────────────────────────────────▶ browser dashboard
 └────────────────────────────────────────────┼────────┘        (shove, load, priority, kill)
   controller (prio 40, or 8 when demoted) ◀──┘
   aiload: one busy thread per CPU at prio 9
```

1. A 1 kHz timer pulse wakes the plant's physics thread, which steps a nonlinear inverted-pendulum
   model of the robot (`src/physics.h`) and publishes a noisy tilt sample.
2. The controller is blocked in `read("/dev/imu")`. The plant's resource manager holds every read
   and replies to it with the next sample, exactly like a data-ready IMU driver.
3. The controller computes the motor force (full state feedback) and sends it with `MsgSend` on
   the plant's `name_attach` channel. A command must answer the latest sample before the next step,
   or it counts as a missed deadline. Three missed steps in a row and the motor watchdog cuts power.
4. The supervisor thread spawns the controller and restarts it the moment `waitpid` reports it dead.
5. The dashboard changes the controller's priority with `SchedSet()`. A starved controller never
   runs, so it could never read a new priority itself.
6. Normally the plant's motor thread receives each command at the controller's priority: QNX
   message passing passes the sender's priority to the receiver. "Priority inheritance off" moves
   the controller to a second channel created with `_NTO_CHF_FIXED_PRIORITY`, served by a thread
   that stays at priority 5. The reply to each command names the channel for the next one, and
   the controller connects to it with `ConnectAttach()`.

## Where QNX 8.0 is used

| What | QNX APIs | File |
|---|---|---|
| 1 kHz physics clock | `ChannelCreate(_NTO_CHF_PRIVATE)`, `SIGEV_PULSE_INIT`, `timer_create`, `MsgReceivePulse` | [`src/plant.c`](src/plant.c) `physics()` |
| Simulated IMU driver | Resource manager: `resmgr_attach`, `iofunc_func_init`, a custom `io_read` that returns `_RESMGR_NOREPLY` and replies later with `MsgReply` | [`src/plant.c`](src/plant.c) `imu_read()`, `step_locked()` |
| Motor commands | `name_attach` / `name_open`, `MsgReceive`, `MsgSend`, `MsgReply`, `_PULSE_CODE_DISCONNECT`; the receiving thread inherits the sender's priority | [`src/plant.c`](src/plant.c) `motor()`, [`src/controller.c`](src/controller.c) |
| Latency measurement | `ClockCycles()`, `SYSPAGE_ENTRY(qtime)->cycles_per_sec` | [`src/plant.c`](src/plant.c) |
| Priority inheritance on or off | Default channel (receiver inherits the sender's priority) vs. `ChannelCreate(_NTO_CHF_FIXED_PRIORITY)`; `ConnectAttach(..., _NTO_SIDE_CHANNEL, ...)`; `SchedSet` on one thread to release a stuck command | [`src/plant.c`](src/plant.c) `motor()`, `motor_fixed()`, `command()`; [`src/controller.c`](src/controller.c) |
| Priorities and restarts | `SCHED_FIFO` threads with explicit priorities, `SchedSet`, `posix_spawn`, `waitpid` | [`src/plant.c`](src/plant.c), [`src/protocol.h`](src/protocol.h) |
| Saturating load | One `SCHED_FIFO` thread per CPU from `_syspage_ptr->num_cpu` | [`src/aiload.c`](src/aiload.c) |

## Build and run

**Tested with:** QNX SDP 8.0 (`com.qnx.qnx800`, free QNX Everywhere license) · target **QEMU
`virt`, aarch64le**, image built with `mkqnximage` · toolchain **`qcc -Vgcc_ntoaarch64le`** from the
SDP. The same aarch64le binaries should run on a Raspberry Pi 4 or 5 with the QNX 8.0 quick start
image; that is untested.

### Any host with QNX SDP 8.0 (Linux or Windows)

```sh
source ~/qnx800/qnxsdp-env.sh
make                                  # build/aarch64le/{plant,controller,aiload,dashboard.html}
scp build/aarch64le/* run.sh root@<target>:/tmp/balance-bot/
ssh root@<target> 'cd /tmp/balance-bot && sh run.sh'
```

Then open `http://<target>:8790`. With QEMU user networking, forward the port when you start the
VM, for example `-netdev user,id=net0,hostfwd=tcp:127.0.0.1:8790-:8790`, and open
`http://localhost:8790`.

The plant needs root: it registers `/dev/imu` and raises thread priorities. `run.sh` starts it in
the background and returns. Run it again to restart everything.

### On a Mac

QNX SDP 8.0 has no macOS host tools. This project was developed on an Apple Silicon Mac with
[qMora](https://github.com/crjstobal/qmora), an independent open-source app that runs the SDP's
`qcc` in a Linux container and QNX targets in QEMU. qMora is not part of this project. With it,
copy this folder to `~/Developer/qMora/balance-bot`, then press **Run** in qMora's Projects page.
`qmora.json` lists the files it copies, and it forwards port 8790 to `http://localhost:8790`.

### Host test (no QNX needed)

```sh
make test
```

This checks the physics and the balance law: the robot balances for 10 s and survives a shove,
falls in about 1.25 s with no controller, and rides out a long controller outage.

## Dashboard controls

| Button | What it does on the target |
|---|---|
| ⟵ Shove / Shove ⟶ | Adds 1.5 rad/s of tilt rate, a hard push |
| Start / Stop AI vision load | Spawns or kills `aiload`: one busy thread per CPU at priority 9 |
| Demote / Restore controller | `SchedSet` to priority 8 (below the AI job) or 40 (above it) |
| Turn off / on priority inheritance | Sends motor commands to the fixed-priority channel (thread stays at 5) or back to the inheriting one |
| Kill controller | `SIGKILL`; the supervisor restarts it and reports how long that took |
| Stand up | Resets the robot upright. A fallen robot also stands up again after 2 s |

## Layout

```
src/physics.h     robot model and balance law (shared by the plant and the host test)
src/protocol.h    names, priorities and message formats
src/plant.c       physics, /dev/imu, motor channel, supervisor, dashboard server
src/controller.c  the balance loop
src/aiload.c      the CPU-saturating "AI vision" workload
web/dashboard.html  the dashboard (no external dependencies)
tests/sim_test.c  host test of the physics and balance law
run.sh            starts everything on the target
qmora.json        project file for qMora (optional)
```

## License

MIT. See [LICENSE](LICENSE).
