# Protocol between a client (panel, Python) and `liralab_state_machine`

TCP, port 5026 by default (`liralab_state_machine [port] [urdf]`). One client at a time.
**Every message is one text line ending with `\n`**, in both directions. The first word is the message type.

## States

```
                 REGISTER <name>                      FORCE
   REGISTER_EPISODE <──────────────── START ────────────────> Z_FORCE_CONTROL
          │                         ▲     ▲                   │        ▲
          └── QUIT / STOP_RECORD ───┘     └────── QUIT ───────┤        │ RESUME
                                          ▲                   ▼        │
                                          └────── QUIT ────── RECOVERY ┘
```

- `QUIT`, or the client disconnecting, always goes back to `START`: robot thread stopped, recording stopped
  (partial episode saved), force sensor closed.
- `EXIT` or Ctrl-C ends the program from any state.
- On every state change the C++ sends `STATE <name>`. A client that connects receives `STATE START`.

## Client → C++

| State | Command | Effect |
|---|---|---|
| START | `REGISTER <dataset name>` | → REGISTER_EPISODE: opens the dataset folder, camera and CAN, starts hand guidance |
| START | `MANUAL` | → MANUAL: arm only, the robot holds its pose in its own position control |
| START | `FORCE` | → Z_FORCE_CONTROL: starts hand guidance and waits for `RUN` |
| REGISTER_EPISODE | `RECORD [samples]` | starts recording (default 600 samples = 60 s at 10 Hz; `0` = until `STOP_RECORD`) |
| REGISTER_EPISODE | `STOP_RECORD` | writes the CSV, → START |
| Z_FORCE_CONTROL (set-up) | `RUN` | sends the initial `ROBOT` pose, torque control 3 s, opens the F/T sensor (tare), starts the loop |
| Z_FORCE_CONTROL (loop) | `TARGET x;y;z;fz` | one step of `ZForceControl::RunControlHybrid(x, y, fz)` (z comes from the force PID) |
| Z_FORCE_CONTROL (loop) | `TARE` | tare of the F/T sensor at the next step. **Do not use it: not sent by the panel.** A second tare on the same sensor object replaces the first instead of adding to it (`CanDevice::GetWrenchCompensated`), and Fz jumps by the raw offset (about 36 N) |
| Z_FORCE_CONTROL (loop) | `RECOVERY` | → RECOVERY |
| RECOVERY | `RESUME` | → Z_FORCE_CONTROL loop (no new set-up) |
| MANUAL | `JOG joint;deg;speed` | one joint (1-7) by at most 10 deg, peak speed in deg/s (at most 30) |
| MANUAL | `MOVE q1;...;q7;speed` | to these joint angles (deg), all joints together |
| MANUAL | `HAND ON` / `HAND OFF` | hand guidance with the button on the wrist: moves refused while ON |
| MANUAL | `HALT`, `CLEAR_FAULTS` | stops the move; clears the faults of the robot |
| any | `QUIT` | → START |
| any | `EXIT` | ends the program |

**Force-control loop is lock-step:** the C++ sends one `ROBOT` line, then waits for one command; every command
in the loop (also a wrong one) is answered by the next `ROBOT` line. While waiting the robot keeps the last
equilibrium pose.

## C++ → client

| Message | Content |
|---|---|
| `STATE <name>` | `START`, `REGISTER_EPISODE`, `Z_FORCE_CONTROL`, `RECOVERY`, `MANUAL`, `EXIT` |
| `ROBOT v0;v1;...;` | tool pose: `x;y;z;r11;r12;r13;r21;r22;r23;r31;r32;r33;` (+ `fx;fy;fz;` in the force loop), same order as the old `WriteRobotState`. During hand guidance (REGISTER_EPISODE, and Z_FORCE_CONTROL before `RUN`) the pose alone is also sent every 200 ms |
| `JOINTS q1;...;q7;moving;hand;fault;` | MANUAL only, every 150 ms: degrees, then 0/1 flags (followed by a `ROBOT` pose line) |
| `INFO <text>` | what is happening / what the C++ is waiting for |
| `ERROR <text>` | command refused; the state does not change |

## Manual moves

Refused or stopped by the C++ (`RunManual()` in `StateMachine.hpp`): tip (`end_effector_link`, the flange side of the
probe, not its end) out of x 0…0.60, y ±0.60, z ≥ 0.20 m, joints 2, 4, 6 within 3 deg of their limit, a joint more than
3 deg off its path, faster than chosen, or not moving for 1.5 s. `QUIT` and a client that disconnects stop the arm.

## Recovery

Not implemented yet: in RECOVERY the torque control holds the last equilibrium pose. Entered only with the
`RECOVERY` command; the automatic conditions go in `StateMachine::NeedsRecovery()` (TODO).

## Try it

```bash
ros2 run liralab_kinova liralab_state_machine        # on the lab PC
python3 panel/cpp_client.py                          # type the commands, see the replies
```
