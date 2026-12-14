# Balance Bot

**A ball-balancing robot kept upright by a neural network on QNX 8.0, and a live 3D dashboard
that lets you talk to it and try to knock it over.** Type "go to the window" and an on-device
language model turns it into a target while the network rolls the robot there. Shove it from
any side, run the language model on every CPU beside it, kill its controller, give it the wrong
priority, or turn off priority inheritance in the service it depends on, and watch what holds
and what doesn't.

**[▶ Demo video (2:22)](https://www.youtube.com/watch?v=DyZ9s6By5Ak)**, recorded on QNX 8.0 in QEMU ·
**[Try it in your browser](https://sppdd.github.io/balance-bot/)**, no install: shove the robot and load a faulty
network (the physics, network and safety monitor ported to JavaScript and checked against the C code by
`make port-test`), and play recordings made on QNX 8.0 of what needs QNX's scheduler: AI load on every
CPU, the wrong priority, priority inheritance off, killing the controller and talking to it.

![The 3D dashboard: the robot rolls toward the window after the command "roll over to the window"; the language model's decision is shown under the command box; it runs at 183 tokens/s on 8 CPUs at priority 9 while the neural network balances the robot in 1-4 µs per decision at priority 40](docs/dashboard.jpg)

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

Measured on QNX 8.0 in a hardware-accelerated QEMU virtual machine (8 CPUs, 8 GB) on an Apple
Silicon Mac. The AI load is a real language model: Qwen2.5-0.5B-Instruct running in llama.cpp on
all 8 CPUs at priority 9 (see [Real AI load](#real-ai-load)). Absolute numbers will differ on real
hardware; the contrasts are what matter.

The robot is balanced by a small neural network trained with reinforcement learning (see
[Neural balance policy](#neural-balance-policy)); a dashboard switch swaps in a hand-designed
controller for comparison. The results below hold for both.

| Scenario | Result |
|---|---|
| Normal running | Balances; the network decides in 2.5 µs on average; no missed 1 ms deadlines |
| Language model on every CPU (priority 9), 163–181 tokens/s | Still balances; worst sample-to-motor response 8–13 µs; no missed deadlines; survives a shove |
| Kill the controller (`SIGKILL`) | Supervisor restarts it in **0.9 ms**; at most one deadline missed; the robot doesn't wobble |
| Demote the controller to priority 8, below the AI job | Every deadline missed, the motor watchdog cuts power, the robot falls |
| Restore priority 40 while the model still runs | The robot stands up again and balances |
| Turn off priority inheritance (motor service on a fixed-priority channel at 5), no load | Still balances; no missed deadlines |
| Same, then start the model. The controller stays at priority 40 | Every deadline missed: every motor command waits behind the AI job, and the robot falls |
| Turn priority inheritance back on, model still running | The robot recovers; worst response under 12 µs |
| Shove from each of the four sides, model running | Rights itself every time; no missed deadlines |
| Type a command ("go to the dock") | The model picks a target in about 0.9 s; the network rolls the robot there, diagonally if need be, and stops within 4 cm |
| Load a faulty network (its output inverted, like a bad model update), model running | The safety monitor hands control to the hand-designed law before the robot can fall, three times in about 2 s, then switches the network off; no fall, no missed deadlines |
| Kill the controller with the robot at the window, or stand it up away from its target | The new controller anchors to where the robot is, then heads for the target; no fall |

The model keeps generating text through all of this: the controller takes the CPU for a few
microseconds every millisecond, and the model gets the rest. Responses are faster with the model
running than without it: in the virtual machine, an idle CPU sleeps and takes tens of
microseconds to wake, while a busy one is already awake.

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
   llmload: a language model (llama.cpp), one thread per CPU at prio 9
            (aiload, a synthetic busy loop, if no model is installed)
```

1. A 1 kHz timer pulse wakes the plant's physics thread, which steps the robot: it balances on a
   ball, so it can lean and roll in any direction. As in the usual design of ball-balancing
   robots (the decoupled planar model), each horizontal axis is a nonlinear inverted-pendulum
   (`src/physics.h`). It publishes a noisy sample of both axes.
2. The controller is blocked in `read("/dev/imu")`. The plant's resource manager holds every read
   and replies to it with the next sample, exactly like a data-ready IMU driver.
3. The controller computes the ball drive's force on each axis with the neural network (or the
   hand-designed law),
   times it with `ClockCycles()`, and sends both with `MsgSend` on the plant's `name_attach`
   channel. A command must answer the latest sample before the next step, or it counts as a missed
   deadline and is dropped: it was computed from stale data. Three missed steps in a row and the
   motor watchdog cuts power.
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
| Safety monitor | Runs inside the 1 ms loop at priority 40; when it switches the network off, the controller says so in its `MsgSend` (`motor_cmd.flags`) and the plant changes the law in its reply | [`src/policy.h`](src/policy.h) `safety_step()`, [`src/controller.c`](src/controller.c), [`src/plant.c`](src/plant.c) `handle_motor_cmd()` |
| Neural balance policy | Inference timed with `ClockCycles()` / `SYSPAGE_ENTRY(qtime)->cycles_per_sec`; balance law chosen through the `MsgReply` | [`src/controller.c`](src/controller.c), [`src/policy.h`](src/policy.h) |
| Language commands and targets | The same shared memory both ways: the plant writes the command and bumps a counter with `__atomic_store_n(..., __ATOMIC_RELEASE)`; llmload writes the target back; the physics thread reads it with one `__atomic_load_n` per step and clamps it | [`src/plant.c`](src/plant.c) `step_locked()`, `set_target_locked()`, `command()`; [`src/llmload.cpp`](src/llmload.cpp) `steer_prompt()`, `steer_target()` |
| Real AI load | `SchedSet(0, 0, SCHED_RR, 9)` before llama.cpp starts, so all its worker threads inherit priority 9; status for the dashboard in POSIX shared memory (`shm_open`, `mmap`) behind a seqlock | [`src/llmload.cpp`](src/llmload.cpp) `main()`, `publish()`; [`src/plant.c`](src/plant.c) `send_ai()` |
| Synthetic load (no model) | One `SCHED_FIFO` thread per CPU from `_syspage_ptr->num_cpu` | [`src/aiload.c`](src/aiload.c) |

## Build and run

**Tested with:** QNX SDP 8.0 (`com.qnx.qnx800`, free QNX Everywhere license) · target **QEMU
`virt`, aarch64le, 8 CPUs, 8 GB**, image built with `mkqnximage` · toolchain **`qcc -Vgcc_ntoaarch64le`** from the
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

### Real AI load

Without a model, the AI button runs `aiload`, a synthetic busy loop. To run a real language model
instead, build `llmload` and copy a model to the target:

```sh
make llm      # downloads llama.cpp b9006 and QNX's patch, cross-compiles, links build/aarch64le/llmload
curl -LO https://huggingface.co/Qwen/Qwen2.5-0.5B-Instruct-GGUF/resolve/main/qwen2.5-0.5b-instruct-q4_k_m.gguf
scp build/aarch64le/llmload root@<target>:/tmp/balance-bot/
scp qwen2.5-0.5b-instruct-q4_k_m.gguf root@<target>:/dev/shmem/qwen.gguf   # 491 MB, kept in RAM
```

`make llm` needs `cmake`, `curl` and `patch` on the host. With qMora on a Mac, whose build
container has neither `cmake` nor `patch`: run `make llama-src` on the Mac first, then
`make llm CMAKE=<path to a Linux x86_64 cmake>` in the container. It builds llama.cpp at the version QNX ports
(tag `b9006`, from QNX's own recipe in
[qnx-ports/aports `extra/llama.cpp`](https://github.com/qnx-ports/aports/tree/main/extra/llama.cpp))
with QNX's platform patch, using [`qnx/aarch64le.cmake`](qnx/aarch64le.cmake). QNX's recipe
builds on a QNX machine; cross-compiling from the SDP needed two more things:
`-D_QNX_SOURCE` (llama.cpp asks for strict POSIX, which hides the QNX extensions its patch uses)
and `libsocket` for the socket calls. `libc++` is linked statically because the default image
doesn't include it. The model lives in `/dev/shmem` because the default image's disk is 63 MB;
use any path with `./llmload <model.gguf>`. It needs under 1.2 GB of RAM.

Its worker threads busy-wait for work (llama.cpp's `--poll 100`, as a latency-tuned inference
server runs), so the model leaves no idle CPU for a demoted controller to slip into. With the
default sleeping workers, the gaps between work items let about 1 in 20 of a demoted
controller's commands through on 8 CPUs, enough to keep this robot up. Busy-waiting needs
round-robin scheduling: under `SCHED_FIFO` a spinning worker never yields to a same-priority
peer that the robot preempted, and generation dropped to 2 tokens/s. `SCHED_RR` time slices hand
the CPU back: 183 tokens/s.

### Neural balance policy

The controller's default balance law is a neural network: 4 inputs (position, speed, tilt, tilt
rate), two hidden layers of 16 `tanh` units, one output (motor force), 369 weights in all
([`src/policy.h`](src/policy.h)). It has a fixed amount of arithmetic, no allocation and no
data-dependent branches, so it takes the same couple of microseconds every time; the dashboard
shows its worst inference time each second, against a 1000 µs budget.

It was trained by reinforcement learning on the same physics code the target runs
([`tools/train_policy.c`](tools/train_policy.c)): evolution strategies (Salimans et al., 2017),
scored on how well the robot stays up and reaches a target from random starts, with sensor
noise, random shoves and a new target partway through each episode, and with no expert
controller to copy. Training takes about 4 minutes on a laptop CPU, and writes
the weights to [`src/policy_weights.h`](src/policy_weights.h), compiled into the controller:

```sh
make policy
```

On 1000 random episodes it never saw, with shoves up to 2.5 rad/s, neither controller lets the
robot fall. The network holds it about 18% straighter (RMS tilt 0.054 rad against 0.066 rad) for
about 30% more motor effort, and both drive to targets across the floor and stop within 4 cm.
The robot uses it once per axis: two inferences per millisecond.

### Talking to the robot

With the AI load running, the box under the robot takes a command in plain English. The two
AIs split the work the way robots that use language models do:

- **The language model decides where to go, about once a second, at priority 9.** The floor is
  a room with a place in each corner (dock, door, table, window) and the centre. The model turns
  the command into an intent, never a motor force. A grammar (GBNF) forces its reply into
  `{"place": "dock" | "door" | "table" | "window" | "centre" | "here", "right": <metres>,
  "forward": <metres>, "say": "..."}`, and llmload works out the position. A 0.5B model names a
  place reliably but gets arithmetic like "half a metre right of 0.5" wrong, so it never does
  any. It got 14 of 17 test commands right, every place among them; the misses were relative
  moves along the wrong axis and one place it didn't pick. A miss sends the robot to the wrong
  spot, never off the floor.
- **The plant checks the target** (finite numbers, each clamped to ±1.8 m) before anything uses it.
  The language model never drives the motor.
- **The neural network drives there, every millisecond, at priority 40.** The controller moves
  a reference toward the target at 0.4 m/s and balances about it, so the network sees errors no
  bigger than those it was trained on.

The command reaches llmload through the same shared memory as its status, and the target comes
back the same way: the plant's physics thread picks it up with one atomic load per step, without
a system call or a lock. Clicking the floor sets a target directly, without the model.

Between commands the robot says how it is doing, in one sentence: "Rolling toward the window,
1.4 metres left to go", or "I fell over, standing back up now". Ten times a second the physics
thread copies its position, target, lean and counters into the same shared memory; llmload turns
them into plain facts (nearest place, distance to go) and the model only phrases them, so it
cannot invent a position. That keeps every CPU busy with real inference, and the text on screen
is about the robot.

### Safety monitor

A learned controller can be wrong in ways nobody tested, so the network never has the last word.
Every millisecond the controller also computes the hand-designed law and runs a safety monitor
(a simplex architecture, [`src/policy.h`](src/policy.h) `safety_step()`):

- **It predicts the lean 0.1 s ahead** (lean plus 0.1 s of lean rate). Past 0.40 rad (23°), or
  if the network outputs a number that isn't finite, the hand-designed law drives from that very
  sample. A plain lean limit was too late: an inverted network has the robot falling at 5 rad/s
  by the time it leans 0.3 rad, and nothing can catch it then. The prediction catches it at about
  80 ms, early enough every time.
- **It hands back** after half a second of calm (under 0.05 rad and 0.5 rad/s).
- **It decides whose fault a trip was.** A hard shove trips it too, so a trip counts against the
  network only if the network had been pushing against the hand-designed law (by more than 4 N)
  for 20 ms, and the controller had every sample for the last second: after missed deadlines the
  lean is the scheduler's fault. Three trips like that in 10 s, or one non-finite output, switch
  the network off until the operator turns it back on.

The thresholds come from the host test: a healthy network never trips with dashboard shoves, and
with very hard ones (3 rad/s every 2.5 s) the backup takes over 567 times in 200 runs without
once blaming the network. An inverted network is blamed every time, and switched off after three
trips in all 200 runs; none of them fell. On QNX with the language model on every CPU, a faulty
network was caught three times and switched off in about 2 s, without a fall or a missed
deadline. Both laws and the monitor together take 1–4 µs per sample.

### Host test (no QNX needed)

```sh
make test
```

This checks the physics and both balance laws: the robot balances for 10 s and survives a shove,
falls in about 1.25 s with no controller, rides out a long controller outage, stays up on 1000
unseen random episodes, and drives to +1.5 m, −1.5 m and back. It also runs the safety monitor
against a healthy network, an inverted one and one that outputs NaN.

## Dashboard controls

| Button | What it does on the target |
|---|---|
| Shove ← ↑ ↓ → | Adds 1.5 rad/s of lean rate in that direction, a hard push |
| Start / Stop AI load | Spawns or kills `llmload` (a language model on every CPU at priority 9), or `aiload` without a model |
| Demote / Restore controller | `SchedSet` to priority 8 (below the AI job) or 40 (above it) |
| Turn off / on priority inheritance | Sends motor commands to the fixed-priority channel (thread stays at 5) or back to the inheriting one |
| Kill controller | `SIGKILL`; the supervisor restarts it and reports how long that took |
| Command box and examples | Sends the text to the language model, which sets a target (needs the AI load running) |
| Click the floor | Sets the target there directly |
| Load a faulty network / the good network | Runs the network with its output inverted, to watch the safety monitor catch it |
| Switch to hand-designed control / to the neural network | Tells the controller, in its next motor reply, which balance law to run |
| Stand up | Resets the robot upright. A fallen robot also stands up again after 2 s |

## Layout

```
src/physics.h     robot model and balance law (shared by the plant and the host test)
src/protocol.h    names, priorities and message formats
src/plant.c       physics, /dev/imu, motor channel, supervisor, dashboard server
src/controller.c  the balance loop
src/policy.h      the neural balance policy and its safety monitor (shared by the controller, trainer and host test)
src/policy_weights.h  its trained weights (generated by make policy)
tools/train_policy.c  trains the policy by reinforcement learning on src/physics.h
src/llmload.cpp   the real AI load: a language model (llama.cpp) on every CPU at priority 9
src/aiload.c      the synthetic AI load, used when no model is installed
qnx/aarch64le.cmake  CMake toolchain file for cross-compiling llama.cpp with the SDP
web/dashboard.html  the dashboard (no external dependencies)
tests/sim_test.c  host test of the physics, both balance laws and the safety monitor
run.sh            starts everything on the target
qmora.json        project file for qMora (optional)
```

## License

MIT. See [LICENSE](LICENSE).
