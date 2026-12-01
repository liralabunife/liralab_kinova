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
| START | `FORCE` | → Z_FORCE_CONTROL: starts hand guidance and waits for `RUN` |
| REGISTER_EPISODE | `RECORD [samples]` | starts recording (default 600 samples = 60 s at 10 Hz; `0` = until `STOP_RECORD`) |
| REGISTER_EPISODE | `STOP_RECORD` | writes the CSV, → START |
| Z_FORCE_CONTROL (set-up) | `RUN` | sends the initial `ROBOT` pose, torque control 3 s, opens the F/T sensor (tare), starts the loop |
| Z_FORCE_CONTROL (loop) | `TARGET x;y;z;fz` | one step of `ZForceControl::RunControlHybrid(x, y, fz)` (z comes from the force PID) |
| Z_FORCE_CONTROL (loop) | `TARE` | tare of the F/T sensor at the next step |
| Z_FORCE_CONTROL (loop) | `RECOVERY` | → RECOVERY |
| RECOVERY | `RESUME` | → Z_FORCE_CONTROL loop (no new set-up) |
| any | `QUIT` | → START |
| any | `EXIT` | ends the program |

**Force-control loop is lock-step:** the C++ sends one `ROBOT` line, then waits for one command; every command
in the loop (also a wrong one) is answered by the next `ROBOT` line. While waiting the robot keeps the last
equilibrium pose.

## C++ → client

| Message | Content |
|---|---|
| `STATE <name>` | `START`, `REGISTER_EPISODE`, `Z_FORCE_CONTROL`, `RECOVERY`, `EXIT` |
| `ROBOT v0;v1;...;` | tool pose: `x;y;z;r11;r12;r13;r21;r22;r23;r31;r32;r33;` (+ `fx;fy;fz;` in the force loop), same order as the old `WriteRobotState`. During hand guidance (REGISTER_EPISODE, and Z_FORCE_CONTROL before `RUN`) the pose alone is also sent every 200 ms |
| `INFO <text>` | what is happening / what the C++ is waiting for |
| `ERROR <text>` | command refused; the state does not change |

## Recovery

Not implemented yet: in RECOVERY the torque control holds the last equilibrium pose. Entered only with the
`RECOVERY` command; the automatic conditions go in `StateMachine::NeedsRecovery()` (TODO).

## Try it

```bash
ros2 run liralab_kinova liralab_state_machine        # on the lab PC
python3 panel/cpp_client.py                          # type the commands, see the replies
```
