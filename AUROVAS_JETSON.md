# Aurovas on the lab Jetson: how to connect and use it

This guide is for anyone who has to use the Aurovas set-up from the web panel: Kinova Gen3 robot, F/T sensor,
ultrasound scanner and the networks (segmentation and imitation-learning policy). Nothing has to be installed on
your computer: a browser is enough.

```
 your PC ──browser──► Jetson :8095  web panel
                        │
                        ├─ container "aurovas"     C++ state machine ──Ethernet──► Kinova Gen3 (192.168.1.10)
                        │                          F/T sensor ──PCAN-USB (pcan0)──► IIT STRAIN sensor
                        ├─ container "aurovas-ml"  segmentation + ACT policy on the GPU
                        └─ ultrasound capture card (/dev/video*)
```

## 1. What has to be connected

| Device | Connection | Check |
|---|---|---|
| Jetson | power on; the panel starts by hand (step 3) | `ping 10.10.10.5` from your PC |
| Kinova Gen3 | Ethernet; the Jetson must reach `192.168.1.10` | the Kinova device in the panel starts without "unreachable" |
| F/T sensor (IIT STRAIN) | PCAN-USB in a Jetson USB port; sensor at **+5 V** (external supply, < 50 mA); 120 Ω between CANH and CANL | **Live view** in the panel (step 4) |
| Ultrasound scanner | capture card in a Jetson USB port | the Ultrasound device in the panel finds `/dev/video*` |
| RealSense (optional) | a USB 3 port (on USB 2 it gives about half the frame rate) | RealSense device in the panel |

Only one program may drive the Kinova at a time: not this panel together with the lab PC or a student's container.

## 2. Reach the Jetson

The panel is at **http://&lt;jetson address&gt;:8095**. Use the address that works from where you are:

| From | Address |
|---|---|
| a PC on the lab cable / hub network | `http://10.10.10.5:8095` |
| anywhere, with Tailscale on the same account as the Jetson | `http://100.79.218.71:8095` |
| the lab Wi-Fi | the Wi-Fi address changes: `ssh` in and run `hostname -I` |

For the commands below you also need `ssh` access to the Jetson (user `jetsonliralab`; ask the lab for the key, there is
no password in this file).

## 3. Start the panel (only if the page does not open)

After a reboot of the Jetson the panel is not running:

```bash
ssh jetsonliralab@10.10.10.5
cd ~/Code/Aurovas/liralab_kinova
panel/aurovas-panel.sh start     # prints the address to open
panel/aurovas-panel.sh status    # running?
panel/aurovas-panel.sh log       # last lines of its log
panel/aurovas-panel.sh stop      # the containers keep running
```

## 4. Use the panel

The page fits one screen: ultrasound and force on the left, state / mode / robot in the middle, devices and log on
the right, the command bar at the bottom. The yellow line at the top always says what to do next. **STOP** (top right,
or the space bar) stops whatever is running and brings the C++ back to START.

### Start the devices (Devices card, in this order)

1. **Docker**: starts the `aurovas` container. *Build C++* compiles the C++ after a change of the code.
2. **F/T sensor**: brings up the CAN bus of the PCAN (`pcan0`, 1 Mbit/s).
   **Live view** plots the sensor live in the Force chart (about 100 Hz). The tare is done in the first 0.3 s, so keep
   the sensor unloaded; *TARE F/T* in the bottom bar redoes it. If nothing arrives in 2 s the log says so: check the
   supply, the cable and the termination. *Probe (all addresses)* looks for the sensor at every CAN address and bitrate.
3. **Kinova Gen3**: starts the C++ state machine (it connects to the robot; it stops at once if `192.168.1.10` does not
   answer). The state goes from OFFLINE to IDLE.
4. **Ultrasound**: checks the capture card.
5. **ML (GPU)**: starts the segmentation / policy server (about 30 s the first time).

### Register an episode (dataset for imitation learning)

1. Mode **Register episode**: dataset name (a new folder: an existing name is refused), samples (600 = 60 s at 10 Hz,
   0 = until SAVE), subject and segmentation checkpoint (only for the live view).
2. **HAND GUIDANCE** (H): move the probe by hand.
3. **RECORD** (S): the C++ saves one ultrasound frame (without mask), the robot state and the force every 100 ms. With
   ML (GPU) on, the ultrasound card shows the newest frame segmented.
4. **SAVE EPISODE**: writes the CSV and goes back to START. Episodes are in `~/Code/Aurovas/datasets/<name>/`.

### Force control

1. Mode **Force control**, subject Phantom / Patient, controller:
   - **Constant force**: the probe stays where it is at START and presses with the target Fz of the Force card.
   - **Policy (IL)**: segmentation + ACT policy move the probe and set the force; the run stops by itself when the
     aorta is found (diameter > 9 mm in 10 frames). Needs ML (GPU). Choose image source, segmentation and policy.
   - **Grid search**: not available yet (needs a GRID state in the C++).
2. **HAND GUIDANCE** (H): put the probe on the belly by hand. With Policy (IL) the networks load now and the
   segmented ultrasound appears.
3. **START** (S): 3 s of torque control, tare of the sensor, then the loop at 10 Hz (force chart, HUD in full screen).
4. **PAUSE** (P) holds the pose, **TARE F/T** (T), **STOP** / space bar back to START.

Full screen ultrasound: **F** or double click.

## 5. Checkpoints of the networks

Copy them on the Jetson, then press **↻ checkpoints** in the Mode card:

```
~/Code/Aurovas/models/seg_aorta/*.pth                         HarD-MSEG segmentation
~/Code/Aurovas/models/policy/<name>/.../pretrained_model/     lerobot ACT (state 6, action 4)
~/Code/Aurovas/models/videos/*.mp4                            test videos usable as image source
```

## 6. Try without the robot

```bash
python3 panel/panel.py                                         # everything simulated, also on a laptop: http://127.0.0.1:8095
python3 panel/panel.py --real --sim-robot --host 0.0.0.0 --port 8096   # on the Jetson: real Docker, ML and GPU,
                                                               # simulated Kinova, F/T and ultrasound recorder
```

With `--sim-robot` the checkpoint lists also offer *random weights* (timing tests) and the test video `VideoAorta.mp4`.

## 7. Problems

| Symptom | What to do |
|---|---|
| The page does not open | step 2 (right address?), then step 3 (panel running?) |
| Kinova: "unreachable" | robot on? Ethernet cable? the Jetson must reach `192.168.1.10` (`ping 192.168.1.10` on the Jetson) |
| F/T Live view: no data | sensor at +5 V, PCAN plugged in, 120 Ω termination; `ip -br link` on the Jetson must show `pcan0` |
| No `pcan0` at all | the JetPack kernel has no PCAN driver: run `docker/jetson/install-peak-usb.sh` (also after a kernel update) |
| On the Jetson `can0` is not the sensor | right: `can0` is the Jetson's own CAN port; the PCAN of the sensor is `pcan0` |
| Force control / episode stops with "F/T sensor not answering" | as Live view: the C++ gives up after 2 s instead of waiting forever |
| ML (GPU): "device cpu" or slow | the `aurovas-ml` container must see the GPU (docker compose sets it); `docker logs aurovas-ml` |
| Policy (IL): "checkpoint not found" | step 5 |

## 8. For maintainers

- Code: branch `web-panel` of this repository, in `~/Code/Aurovas/liralab_kinova` on the Jetson. After a `git pull`:
  *Build C++* in the panel (C++ changes), `panel/aurovas-panel.sh stop && panel/aurovas-panel.sh start` (panel
  changes), `docker compose -f docker/docker-compose.yml build` (Dockerfile changes).
- Protocol between the panel and the C++: `panel/PROTOCOL.md`. Devices, networks and constants: `panel/devices.json`.
- Docker images and data are on the NVMe SSD (`/mnt/ssd`). Datasets and models are symlinks to it.
