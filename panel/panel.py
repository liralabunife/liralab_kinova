#!/usr/bin/env python3
"""Aurovas web panel: devices (Docker, Kinova, F/T, ...), the C++ state machine, force, robot.

Standard library only. Serves index.html and a small JSON API:
  GET  /api/state?since=<log id>   panel state + new log lines
  POST /api/action {"name": ..., ...}

The panel is the client of liralab_state_machine (TCP, see PROTOCOL.md) and answers its lock-step force loop:
  Constant force  TARGET x0;y0;z;fz at loop_hz, x0/y0 = where the probe was at START, fz = target force on the page
  Policy (IL)     one STEP to the ML server (ml/ml_server.py, TCP 5027: segmentation + ACT) per loop step, its
                  action is sent as TARGET (at most loop_hz); the run ends when the aorta is found

  python3 panel/panel.py                         # simulation (a fake state machine), http://127.0.0.1:8095
  python3 panel/panel.py --real --host 0.0.0.0   # on the Jetson: runs the device commands of devices.json
  python3 panel/panel.py --real --sim-robot      # real Docker and ML, simulated Kinova, F/T, ultrasound (no robot)
"""

import argparse
import glob
import json
import math
import os
import random
import re
import signal
import socket
import struct
import subprocess
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
ROOT = os.path.dirname(REPO)          # the Aurovas folder: liralab_kinova, ACT, datasets, models

# Phases shown on the page (the C++ state plus what the panel knows about it)
OFFLINE = "OFFLINE"            # no link to the state machine
IDLE = "IDLE"                  # C++ in START, no mode chosen
READY = "READY"                # C++ in START, mode chosen
HAND = "HAND_GUIDANCE"         # C++ in REGISTER_EPISODE / Z_FORCE_CONTROL, probe moved by hand
STARTING = "STARTING"          # RUN sent, torque control settling
RUNNING = "RUNNING"            # force loop running
RECORDING = "RECORDING"        # episode being recorded
PAUSED = "PAUSED"              # force loop: panel not answering, robot holds its pose
RECOVERY = "RECOVERY"


def expand(cmd):
    return cmd.replace("{repo}", REPO).replace("{root}", ROOT) if cmd else cmd


# ============================================================================ devices
class Device:
    """One entry of devices.json. States: off, starting, on, stopping, error.

    start    command; long-running (kept as a process) unless "oneshot": true
    stop     optional command; otherwise the start process gets SIGINT, then SIGTERM
    check    optional command (exit 0 = on), "@cpp" / "@ml" = the panel is connected to the state machine / ML server
    requires ids of devices that must be on first
    actions  extra one-shot buttons [{"label", "cmd"}]
    quiet    optional regex: output lines of the process not copied to the log (per-step prints)
    """

    def __init__(self, cfg, panel):
        self.id = cfg["id"]
        self.name = cfg["name"]
        self.detail = cfg.get("detail", "")
        self.start_cmd = expand(cfg.get("start", ""))
        self.stop_cmd = expand(cfg.get("stop", ""))
        self.check_cmd = expand(cfg.get("check", ""))
        self.oneshot = cfg.get("oneshot", False)
        self.requires = cfg.get("requires", [])
        self.actions = [{"label": a["label"], "cmd": expand(a["cmd"])} for a in cfg.get("actions", [])]
        self.quiet = re.compile(cfg["quiet"]) if cfg.get("quiet") else None   # output lines not shown in the log
        self.panel = panel
        self.state = "off"
        self.info = ""
        self.proc = None
        self.busy = False          # a start/stop/action command is running
        self.t_change = 0.0
        # simulated: nothing is run. With --sim-robot also the ultrasound (its frames are recorded by the C++, fake there)
        self.sim = panel.mock or (panel.sim_robot and self.id in ("kinova", "ft", "echo"))

    def as_dict(self):
        return {"id": self.id, "name": self.name, "detail": self.detail, "state": self.state, "info": self.info,
                "can_start": bool(self.start_cmd) or bool(self.check_cmd), "busy": self.busy, "sim": self.sim,
                "actions": [a["label"] for a in self.actions], "requires": self.requires,
                "active": [a["label"] for a in self.actions if a["cmd"] == "@ft_live" and self.panel.ft_live.on]}

    def start(self):
        (self.mock_start if self.sim else self.real_start)()

    def stop(self):
        (self.mock_stop if self.sim else self.real_stop)()

    def set(self, state, info=None):
        if state != self.state:
            self.t_change = time.time()
        self.state = state
        if info is not None:
            self.info = info

    # ------------------------------------------------------------------- mock
    def mock_start(self):
        self.set("starting", "starting...")

    def mock_stop(self):
        self.set("stopping", "stopping...")

    def mock_tick(self):
        if self.state == "starting" and time.time() - self.t_change > 1.5:
            self.set("on", "on (simulated)")
            self.panel.log(f"{self.name}: on")
        elif self.state == "stopping" and time.time() - self.t_change > 0.8:
            self.set("off", "")
            self.panel.log(f"{self.name}: off")

    # ------------------------------------------------------------------- real
    def _run(self, cmd, label, timeout=None):
        """One-shot command, output to the log. Returns the exit code (or None on timeout)."""
        self.panel.log(f"[{self.id}] $ {cmd}")
        try:
            p = subprocess.Popen(cmd, shell=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                 start_new_session=True)
            t0 = time.time()
            for line in p.stdout:
                self.panel.log(f"[{self.id}] {line.rstrip()}")
                if timeout and time.time() - t0 > timeout:
                    os.killpg(p.pid, signal.SIGTERM)
                    return None
            return p.wait()
        except Exception as e:
            self.panel.log(f"[{self.id}] {label} failed: {e}", "bad")
            return -1

    def check(self):
        if not self.check_cmd:
            return None
        if self.check_cmd == "@cpp":
            return self.panel.link.connected
        if self.check_cmd == "@ml":
            return self.panel.ml.connected
        try:
            return subprocess.run(self.check_cmd, shell=True, capture_output=True, timeout=5).returncode == 0
        except subprocess.TimeoutExpired:
            return False

    def real_start(self):
        if self.busy:
            return
        if not self.start_cmd:                       # check-only device
            ok = self.check()
            self.set("on" if ok else "error", "available" if ok else "not found")
            self.panel.log(f"{self.name}: {self.info}", "info" if ok else "warn")
            return
        if self.oneshot:
            self.set("starting", "starting...")
            self.busy = True

            def work():
                code = self._run(self.start_cmd, "start")
                self.busy = False
                ok = self.check() if self.check_cmd else code == 0
                self.set("on" if ok else "error", "" if ok else f"start failed (exit {code})")
                self.panel.log(f"{self.name}: {'on' if ok else self.info}", "info" if ok else "bad")
            threading.Thread(target=work, daemon=True).start()
            return
        if self.proc and self.proc.poll() is None:
            return
        self.panel.log(f"[{self.id}] $ {self.start_cmd}")
        self.proc = subprocess.Popen(self.start_cmd, shell=True, start_new_session=True,
                                     stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        self.set("starting", f"pid {self.proc.pid}")
        proc = self.proc
        threading.Thread(target=self._pump, args=(proc,), daemon=True).start()

    def _pump(self, proc):
        for line in proc.stdout:
            line = line.rstrip()
            if line and not (self.quiet and self.quiet.search(line)):
                self.panel.log(f"[{self.id}] {line}")

    def real_stop(self):
        if self.busy:
            return
        self.set("stopping", "stopping...")
        self.busy = True

        def work():
            if self.stop_cmd:
                self._run(self.stop_cmd, "stop", timeout=60)
            if self.proc and self.proc.poll() is None:
                try:
                    pgid = os.getpgid(self.proc.pid)
                    if not self.stop_cmd:
                        os.killpg(pgid, signal.SIGINT)
                    try:
                        self.proc.wait(8)
                    except subprocess.TimeoutExpired:
                        os.killpg(pgid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
            self.proc = None
            self.busy = False
            ok = self.check() if self.check_cmd and not self.check_cmd.startswith("@") else False
            self.set("on" if ok else "off", "still running" if ok else "")
            self.panel.log(f"{self.name}: {'still on' if ok else 'off'}", "warn" if ok else "info")
        threading.Thread(target=work, daemon=True).start()

    def real_action(self, label):
        act = next((a for a in self.actions if a["label"] == label), None)
        if not act or self.busy:
            return False
        self.busy = True
        prev_info = self.info
        self.info = f"{label}..."

        def work():
            code = self._run(act["cmd"], label)
            self.busy = False
            self.info = prev_info
            self.panel.log(f"{self.name}: {label} {'done' if code == 0 else f'failed (exit {code})'}",
                           "info" if code == 0 else "bad")
        threading.Thread(target=work, daemon=True).start()
        return True

    def real_tick(self):
        """Every ~2 s: follow the process and the check command (also changes made outside the panel)."""
        if self.busy or self.state == "stopping":
            return
        if self.proc is not None:
            code = self.proc.poll()
            if code is not None:
                self.proc = None
                self.set("off" if code in (0, -2, 130) else "error", "" if code in (0, -2, 130) else f"exited with {code}")
                self.panel.log(f"{self.name}: process ended ({code})", "info" if self.state == "off" else "bad")
                return
            if self.check_cmd:
                ok = self.check()
                if ok and self.state != "on":
                    self.set("on", "running")
                    self.panel.log(f"{self.name}: on")
                elif not ok and self.state == "on":
                    self.set("starting", "running, not reachable")
            elif self.state == "starting":
                self.set("on", "running")
            return
        if self.check_cmd and self.state in ("off", "on", "error"):
            ok = self.check()
            if ok and self.state != "on":
                self.set("on", "on (found running)" if self.state == "off" else "on")
            elif not ok and self.state == "on":
                self.set("off", "")
                self.panel.log(f"{self.name}: off", "warn")


# ============================================================================ links
class CppLink:
    """TCP client of liralab_state_machine: one line per message, every received line goes to panel.on_line."""

    def __init__(self, panel, host, port):
        self.panel, self.host, self.port = panel, host, port
        self.sock = None
        self.connected = False
        self.lock = threading.Lock()
        threading.Thread(target=self._loop, daemon=True).start()

    def wanted(self):
        d = self.panel.devices.get("kinova")
        return d is None or d.state in ("starting", "on")

    def _loop(self):
        while True:
            if not self.wanted():
                time.sleep(0.5)
                continue
            try:
                s = socket.create_connection((self.host, self.port), timeout=2)
            except OSError:
                time.sleep(1.0)
                continue
            s.settimeout(None)
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            with self.lock:
                self.sock, self.connected = s, True
            self.panel.log(f"Connected to the state machine ({self.host}:{self.port})")
            buf = b""
            try:
                while True:
                    data = s.recv(65536)
                    if not data:
                        break
                    buf += data
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        self.panel.on_line(line.decode(errors="replace").strip())
            except OSError:
                pass
            with self.lock:
                self.sock, self.connected = None, False
            s.close()
            self.panel.on_disconnect()

    def send(self, line):
        with self.lock:
            if not self.sock:
                return False
            try:
                self.sock.sendall((line + "\n").encode())
                return True
            except OSError:
                return False


class MlLink:
    """TCP client of ml/ml_server.py: one request line, one reply line. Connected while the ML device is on."""

    def __init__(self, panel, host, port, device_id="ml"):
        self.panel, self.host, self.port, self.device_id = panel, host, port, device_id
        self.sock, self.file = None, None
        self.connected = False
        self.lock = threading.Lock()
        threading.Thread(target=self._keep, daemon=True).start()

    def _keep(self):
        while True:
            time.sleep(1.0)
            d = self.panel.devices.get(self.device_id)
            want = d is not None and not d.sim and d.state in ("starting", "on")
            if want and not self.connected:
                try:
                    s = socket.create_connection((self.host, self.port), timeout=2)
                except OSError:
                    continue
                s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                with self.lock:
                    self.sock, self.file, self.connected = s, s.makefile("rb"), True
                self.panel.log(f"Connected to the ML server ({self.host}:{self.port})")
                self.panel.on_ml_connect()
            elif self.connected and not want:
                self.close()
            elif self.connected and not self.lock.locked():
                if self.request("PING", 3) != "PONG":
                    self.close()

    def close(self):
        with self.lock:
            was = self.connected
            if self.sock:
                try:
                    self.sock.close()
                except OSError:
                    pass
            self.sock, self.file, self.connected = None, None, False
        if was:
            self.panel.on_ml_disconnect()

    def request(self, line, timeout=5.0):
        """Reply line, or None if not connected / no answer in time (the link is then closed)."""
        with self.lock:
            if not self.sock:
                return None
            try:
                self.sock.settimeout(timeout)
                self.sock.sendall((line + "\n").encode())
                reply = self.file.readline()
            except OSError:
                reply = b""
        if not reply:
            self.panel.log("ML server: no answer, link closed", "bad")
            self.close()
            return None
        return reply.decode(errors="replace").strip()


class FtLive:
    """Live view of the F/T sensor, read by the panel itself on the CAN bus (IIT STRAIN, see ftSenseHandler.cpp).

    Only listens, so it can run next to the C++ (every CAN_RAW socket gets all frames); it sends the start-transmission
    command (0x20D 07 00) only when the C++ is not using the sensor. Same conversion as CanDevice::GetWrench:
    value = raw * scale / 2^15 - scale - tare, Fx and Tx sign inverted. Tare = mean of the first 0.3 s (and on TARE).
    No gravity compensation of the probe (the C++ does it with the robot pose)."""

    def __init__(self, panel, cfg):
        self.panel = panel
        self.iface = cfg.get("interface", "pcan0")
        self.scales = [float(x) for x in cfg.get("scales", [1566, 1776, 2122, 37, 37, 23])]
        self.on = False
        self.samples = deque(maxlen=3000)        # (t, fx, fy, fz, tx, ty, tz)
        self.hz = None
        self.retare = False
        self.thread = None

    def start(self):
        if self.on:
            return
        self.on = True
        self.samples.clear()
        self.hz = None
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def stop(self, why=None):
        if self.on:
            self.on = False
            self.panel.log("F/T live view stopped" + (f": {why}" if why else ""), "warn" if why else "info")

    def _wrench(self, raw, tare):
        w = [raw[i] * self.scales[i] / 32768.0 - self.scales[i] - tare[i] for i in range(6)]
        w[0], w[3] = -w[0], -w[3]
        return w

    def _frames_sim(self):
        t0 = time.time()
        while self.on:
            time.sleep(0.01)
            t = time.time() - t0
            yield [int(32768 + (0.3 * math.sin(t * 1.3) + random.gauss(0, 0.05)) * 32768 / self.scales[0]),
                   int(32768 + (0.2 * math.cos(t * 0.9) + random.gauss(0, 0.05)) * 32768 / self.scales[1]),
                   int(32768 + (4 + 3 * math.sin(t * 0.5) + random.gauss(0, 0.08)) * 32768 / self.scales[2]),
                   32768, 32768, 32768]

    def _frames_can(self):
        s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            s.bind((self.iface,))
            s.settimeout(0.2)
            if self.panel.cpp_state not in ("REGISTER_EPISODE", "Z_FORCE_CONTROL", "RECOVERY"):
                s.send(struct.pack("<IB3x8s", 0x20D, 2, bytes([0x07, 0x00]).ljust(8, b"\0")))
            raw, have = [0] * 6, set()
            while self.on:
                try:
                    fr = s.recv(16)
                except socket.timeout:
                    yield None                         # lets _run check the time-outs
                    continue
                cid, dlc, data = struct.unpack("<IB3x8s", fr)
                if cid in (0x3DA, 0x3DB) and dlc >= 6:
                    k = 0 if cid == 0x3DA else 3
                    for i in range(3):
                        raw[k + i] = data[2 * i] | (data[2 * i + 1] << 8)
                    have.add(cid)
                    if len(have) == 2:
                        have.clear()
                        yield list(raw)
        finally:
            s.close()

    def _run(self):
        dev = self.panel.devices.get("ft")
        sim = dev is not None and dev.sim
        try:
            frames = self._frames_sim() if sim else self._frames_can()
            t_start, first, tare, acc = time.time(), None, [0.0] * 6, []
            n, t_rate = 0, time.time()
            self.panel.log(f"F/T live view on {'(simulated)' if sim else self.iface}: tare in 0.3 s, keep the sensor unloaded")
            gen = iter(frames)
            while self.on:
                if dev is not None and dev.state != "on":
                    return self.stop("F/T sensor off")
                if first is None and time.time() - t_start > 2.0:
                    return self.stop("no data from the sensor in 2 s (powered? cable? termination?)")
                try:
                    raw = next(gen)
                except StopIteration:
                    return
                if raw is None:
                    continue
                now = time.time()
                first = first or now
                if self.retare:
                    self.retare, acc, tare = False, [], [0.0] * 6
                    first = now
                if now - first < 0.3:                      # tare: mean of the first 0.3 s
                    acc.append(self._wrench(raw, [0.0] * 6))
                    continue
                if acc:
                    m = [sum(a[i] for a in acc) / len(acc) for i in range(6)]
                    m[0], m[3] = -m[0], -m[3]               # back to the raw sign before subtracting
                    tare, acc = m, []
                    self.panel.log("F/T live view: tare done")
                self.samples.append((now, *self._wrench(raw, tare)))
                n += 1
                if now - t_rate >= 1.0:
                    self.hz, n, t_rate = n / (now - t_rate), 0, now
        except OSError as e:
            self.stop(f"{self.iface}: {e.strerror or e}")
        except Exception as e:
            self.stop(f"{type(e).__name__}: {e}")


class FakeStateMachine:
    """Simulation of liralab_state_machine with the same protocol (states, ROBOT lines, lock-step loop)."""

    def __init__(self, panel):
        self.panel = panel
        self.connected = False
        self.state = "START"
        self.loop = False
        self.recording = False
        self.tip = [0.36, -0.04, 0.42]
        self.fz = 0.0
        self.target_fz = 0.0
        self.target_xy = None
        self.tare = 0.0
        self.dataset = ''
        self.t0 = time.time()
        self.lock = threading.Lock()
        threading.Thread(target=self._run, daemon=True).start()

    def _emit(self, line, delay=0.0):
        def go():
            if delay:
                time.sleep(delay)
            if self.connected:
                self.panel.on_line(line)
        threading.Thread(target=go, daemon=True).start() if delay else go()

    def _pose(self, force=False):
        v = self.tip + [1, 0, 0, 0, -1, 0, 0, 0, -1]
        if force:
            t = time.time() - self.t0
            v += [0.3 * math.sin(t * 0.7) + random.gauss(0, 0.1), 0.2 * math.cos(t * 0.5) + random.gauss(0, 0.1),
                  self.fz - self.tare + random.gauss(0, 0.15)]
        return "ROBOT " + "".join(f"{x:.6f};" for x in v)

    def _set_state(self, s, info=None):
        self.state = s
        self._emit(f"STATE {s}")
        if info:
            self._emit(f"INFO {info}")

    def _run(self):
        last = time.time()
        while True:
            time.sleep(0.05)
            dt, last = time.time() - last, time.time()
            kin = self.panel.devices.get("kinova")
            want = kin is not None and kin.state == "on"
            if want and not self.connected:
                self.connected = True
                self.state, self.loop, self.recording = "START", False, False
                self.panel.log("Connected to the state machine (simulated)")
                self._set_state("START", "Waiting: REGISTER <dataset name> | FORCE | EXIT")
            elif not want and self.connected:
                self.connected = False
                self.panel.on_disconnect()
            if not self.connected:
                continue
            hand = self.state == "REGISTER_EPISODE" or (self.state == "Z_FORCE_CONTROL" and not self.loop)
            if hand:
                for i, s in enumerate((0.010, 0.010, 0.005)):
                    self.tip[i] += random.gauss(0, s) * dt * 6
                if int(time.time() * 5) != int((time.time() - dt) * 5):
                    self._emit(self._pose())
            if self.loop:   # PID pulling the contact force towards the target, x/y towards the TARGET
                self.fz += (self.target_fz - self.fz) * min(1.0, dt * 2.0)
                if self.target_xy:
                    for i in (0, 1):
                        self.tip[i] += (self.target_xy[i] - self.tip[i]) * min(1.0, dt * 3.0)

    def send(self, line):
        if not self.connected:
            return False
        cmd, _, arg = line.partition(" ")
        s = self.state
        if cmd == "EXIT":
            self._set_state("EXIT")
            return True
        if cmd == "QUIT":
            if s != "START":
                self.loop = self.recording = False
                self.fz = 0.0
                if s == "REGISTER_EPISODE":
                    self._emit("INFO Recording stopped, partial episode saved")
                self._set_state("START", "Waiting: REGISTER <dataset name> | FORCE | EXIT")
            return True
        if s == "START":
            if cmd == "REGISTER" and arg:
                self.dataset = arg
                self._set_state("REGISTER_EPISODE")
                self._emit(f"INFO Opening dataset '{arg}' (camera + force sensor)")
                self._emit("INFO Hand guidance on. RECORD [samples] to start recording, STOP_RECORD to save, QUIT to leave")
            elif cmd == "FORCE":
                self._set_state("Z_FORCE_CONTROL", "Hand guidance on: position the probe on the belly, then RUN")
            else:
                self._emit(f"ERROR unknown command in START: {cmd}")
        elif s == "REGISTER_EPISODE":
            if cmd == "RECORD" and not self.recording:
                self.recording = True
                n = arg or "600"
                self._emit(f"INFO Recording {n + ' samples' if n != '0' else 'until STOP_RECORD'}")
            elif cmd == "STOP_RECORD" and self.recording:
                self.recording = False
                self._emit(f"INFO Episode saved in '{self.dataset}'")
                self._set_state("START", "Waiting: REGISTER <dataset name> | FORCE | EXIT")
            else:
                self._emit(f"ERROR unknown command in REGISTER_EPISODE: {cmd}")
        elif s == "Z_FORCE_CONTROL":
            if not self.loop:
                if cmd != "RUN":
                    self._emit(f"ERROR unknown command in Z_FORCE_CONTROL (waiting for RUN): {cmd}")
                    return True
                self._emit(self._pose(), 1.0)
                self._emit("INFO Torque control: settling for 3 s", 1.0)

                def ready():
                    time.sleep(4.0)
                    if self.state == "Z_FORCE_CONTROL" and self.connected:
                        self.target_fz, self.tare, self.loop, self.target_xy = 0.0, 0.0, True, None
                        self._emit("INFO Force control ready: one ROBOT line is sent for every command")
                        self._emit(self._pose(True))
                threading.Thread(target=ready, daemon=True).start()
                return True
            if cmd == "TARGET":
                try:
                    t = [float(x) for x in arg.split(";")[:4]]
                    self.target_xy, self.target_fz = t[0:2], t[3]
                except (IndexError, ValueError):
                    self._emit(f"ERROR TARGET needs x;y;z;fz, got: {arg}")
            elif cmd == "TARE":
                self.tare = self.fz
            elif cmd == "RECOVERY":
                self._set_state("RECOVERY", "RECOVERY (not implemented yet): holding position")
                return True
            else:
                self._emit(f"ERROR unknown command in Z_FORCE_CONTROL: {cmd}")
            self._emit(self._pose(True), 0.002)
        elif s == "RECOVERY":
            if cmd == "RESUME":
                self._set_state("Z_FORCE_CONTROL")
                self._emit(self._pose(True))
            else:
                self._emit(f"ERROR unknown command in RECOVERY: {cmd}")
        return True


# ============================================================================ panel
class Panel:
    def __init__(self, cfg, mock, sim_robot=False):
        self.mock = mock
        self.sim_robot = sim_robot or mock       # Kinova and F/T simulated (FakeStateMachine)
        self.cfg = cfg
        self.lock = threading.RLock()     # re-entrant: on_line logs while holding it
        self._log = deque(maxlen=500)
        self._log_id = 0
        self.devices = {d["id"]: Device(d, self) for d in cfg["devices"]}
        self.apps = cfg["apps"]
        self.networks = cfg.get("networks", {})
        self.box = cfg["safety_box"]
        cpp = cfg.get("cpp", {})
        self.loop_hz = float(cpp.get("loop_hz", 10))
        self.fz_max = float(cfg.get("force_max", 12.0))
        self.datasets_dir = os.path.normpath(expand(cfg.get("datasets_dir", "{repo}/../datasets")))

        # selection on the page
        self.app = None
        self.controller = None
        self.phantom = True
        self.selected, self.user_picked, self.choices = {}, set(), {}
        self.dataset = self.new_dataset_name()
        self.samples = 0
        self.fz_target = float(cfg.get("force_target", 5.0))

        # what the state machine is doing
        self.cpp_state = None
        self.run_sent = False
        self.loop_active = False
        self.recording = False
        self.paused = False
        self.t_run = None
        self.pending_tare = False
        self.awaiting_reply = False
        self.next_send = 0.0
        self.hold = None                 # (x, y) kept by the constant-force controller
        self.tip = None
        self.rot = None
        self.wrench = None
        self.t_pose = 0.0
        self.robot_vals = None           # latest ROBOT line of the force loop (pose + wrench)
        self.pose0 = None                # latest pose before the loop: initial pose of the policy
        self.sends = deque(maxlen=30)    # times of the commands sent in the loop (measured rate)

        # ML server (segmentation + policy)
        self.ml_cfg = cfg.get("ml", {})
        self.ml_state, self.ml_info = "off", ""      # off, loading, ready, error
        self.ml_key = None                           # LOAD request in use (json)
        self.ml_loading = False
        self.ml_begun = False
        self.ml_last = None                          # {"diameter", "ms", "frames_ok", "done"} of the last step
        self.result = None                           # last "aorta found" message

        self.scan_networks()
        self.link = (FakeStateMachine(self) if self.sim_robot
                     else CppLink(self, cpp.get("host", "127.0.0.1"), int(cpp.get("port", 5026))))
        self.ml = MlLink(self, self.ml_cfg.get("host", "127.0.0.1"), int(self.ml_cfg.get("port", 5027)))
        self.ft_live = FtLive(self, cfg.get("ft_live", {}))
        threading.Thread(target=self._force_loop, daemon=True).start()
        self.log("Panel started" + (" in simulation" if mock else " with simulated Kinova and F/T" if sim_robot else ""))

    # ------------------------------------------------------------------ log
    def log(self, text, level="info"):
        with self.lock:
            self._log_id += 1
            self._log.append({"id": self._log_id, "t": time.strftime("%H:%M:%S"), "text": text, "level": level})
        if not self.mock or level != "info":
            print(f"[{level}] {text}", flush=True)

    @staticmethod
    def new_dataset_name():
        return time.strftime("episode_%Y%m%d_%H%M%S")

    # ------------------------------------------------------------- networks
    @staticmethod
    def checkpoint_label(path):
        parts = path.rstrip("/").split("/")
        if parts[-1] == "pretrained_model" and len(parts) >= 4 and parts[-3] == "checkpoints":
            label = f"{parts[-4]} · {parts[-2]}"
            try:
                with open(os.path.join(path, "config.json")) as f:
                    label += " · " + json.load(f).get("type", "?")
            except OSError:
                pass
            return label
        return parts[-1]

    def scan_networks(self):
        for nid, net in self.networks.items():
            pats = net.get("glob", [])
            pats = [pats] if isinstance(pats, str) else pats
            paths = [] if self.mock else sorted({p for g in pats for p in glob.glob(expand(g), recursive=True)})
            source = "disk"
            if not paths:
                paths, source = [expand(p) for p in net.get("examples", [])], "examples"
            items = [{"path": p, "label": self.checkpoint_label(p)} for p in paths]
            if net.get("random") and self.sim_robot:          # timing tests without trained weights
                items.append({"path": "random", "label": "random weights (timing test)"})
                paths = paths + ["random"]
            self.choices[nid] = {"list": items, "source": source}
            if self.selected.get(nid) not in paths:
                self.selected.pop(nid, None)
                self.user_picked.discard(nid)
        self.apply_defaults()

    def apply_defaults(self):
        for nid, net in self.networks.items():
            if nid in self.user_picked:
                continue
            want = ((self.sim_robot and net.get("default_sim")) or (self.phantom and net.get("default_phantom"))
                    or net.get("default"))
            paths = [c["path"] for c in self.choices[nid]["list"]]
            self.selected[nid] = next((p for p in paths if want and p.endswith(want)), paths[0] if paths else None)

    # ---------------------------------------------------------------- phase
    def phase(self):
        s = self.cpp_state
        if s is None:
            return OFFLINE
        if s == "START":
            return READY if self.app else IDLE
        if s == "REGISTER_EPISODE":
            return RECORDING if self.recording else HAND
        if s == "Z_FORCE_CONTROL":
            if self.loop_active:
                return PAUSED if self.paused else RUNNING
            return STARTING if self.run_sent else HAND
        if s == "RECOVERY":
            return RECOVERY
        return OFFLINE

    def ctrl(self):
        """Config of the selected force-control controller (or {})."""
        if self.app != "FORCE" or not self.controller:
            return {}
        return self.apps["FORCE"].get("controllers", {}).get(self.controller, {})

    def missing_devices(self, app):
        needs = list(self.apps[app]["needs"]) + (self.ctrl().get("needs", []) if app == "FORCE" else [])
        return [self.devices[d].name for d in needs if d in self.devices and self.devices[d].state != "on"]

    def hint(self):
        ph = self.phase()
        if ph == OFFLINE:
            if self.devices.get("docker") and self.devices["docker"].state != "on":
                return "Start the Docker container, then the Kinova"
            return "Start the Kinova (C++ state machine)"
        if ph == IDLE:
            return "Choose what to do: Register episode or Force control"
        if ph == READY:
            missing = self.missing_devices(self.app)
            if missing:
                return "Start: " + ", ".join(missing)
            return "Press HAND GUIDANCE, then move the probe by hand"
        if ph in (IDLE, READY) and self.result and not self.missing_devices(self.app or "REGISTER"):
            return self.result
        if ph == HAND:
            if self.cpp_state == "REGISTER_EPISODE":
                return "Probe in place? START records the episode"
            if self.ctrl().get("client") == "ml" and self.ml_state != "ready":
                return {"loading": "Loading the networks...", "error": "ML: " + self.ml_info}.get(
                    self.ml_state, "ML server not connected")
            return "Probe on the belly? START begins force control"
        return {STARTING: "Torque control settling, force sensor tare...",
                RECORDING: "Recording: SAVE EPISODE when done",
                PAUSED: "Paused: the robot holds its pose. RESUME or STOP",
                RECOVERY: "Recovery: not implemented yet, STOP to go back"}.get(ph, "")

    # ------------------------------------------------------------ messages
    def send(self, line):
        if not line.startswith(("TARGET", "TARE")):
            self.log(f"→ {line}")
        ok = self.link.send(line)
        if not ok:
            self.log(f"Not sent (no link to the state machine): {line}", "warn")
        return ok

    def on_line(self, line):
        kind, _, rest = line.partition(" ")
        if kind == "ROBOT":
            try:
                v = [float(x) for x in rest.split(";") if x]
            except ValueError:
                return
            if len(v) < 12:
                return
            with self.lock:
                self.tip, self.rot, self.t_pose = v[0:3], v[3:12], time.time()
                if len(v) >= 15:
                    self.wrench = v[12:15]
                    self.robot_vals = v[0:15]
                    if self.cpp_state == "Z_FORCE_CONTROL":
                        if not self.loop_active:
                            self.loop_active = True
                            self.t_run = time.time()
                            self.log(f"Force loop running at {self.loop_hz:g} Hz, holding x={self.hold[0]:.3f} y={self.hold[1]:.3f}"
                                     if self.hold else "Force loop running")
                        self.awaiting_reply = True
                elif not self.loop_active:
                    self.hold = (v[0], v[1])      # latest pose before the loop: where the probe is held
                    self.pose0 = v[0:12]
            return
        if kind == "STATE":
            prev, self.cpp_state = self.cpp_state, rest
            if rest in ("START", "EXIT"):
                self.reset_run()
                self.ml_release()
                if prev == "REGISTER_EPISODE":
                    self.dataset = self.new_dataset_name()
            if rest == "REGISTER_EPISODE":
                self.ml_watch()
            if rest == "Z_FORCE_CONTROL" and prev == "RECOVERY":
                self.awaiting_reply = False
            self.log(f"C++ state: {rest}")
            return
        if kind == "INFO":
            self.log(rest)
            if rest.startswith("Recording") and not rest.startswith("Recording stopped"):
                self.recording, self.t_run = True, time.time()
            return
        if kind == "ERROR":
            self.log("C++: " + rest, "warn")
            return
        self.log(f"C++: {line}")

    def on_disconnect(self):
        if self.cpp_state is not None:
            self.log("State machine disconnected", "warn")
        self.cpp_state = None
        self.reset_run()
        self.ml_release()

    def reset_run(self):
        self.run_sent = self.loop_active = self.recording = self.paused = False
        self.awaiting_reply = self.pending_tare = False
        self.t_run = None
        self.wrench = None
        self.robot_vals = None
        self.ml_begun = False
        self.sends.clear()

    # ------------------------------------------------------------------ ML
    def ml_request_cfg(self):
        ctrl = self.ctrl()
        nets = ctrl.get("networks", [])
        cfg = {"host_root": ROOT, "seg_model": self.networks.get("seg_aorta", {}).get("model", "HarDMSEG")}
        cfg.update(self.ml_cfg.get("params", {}))
        for nid, key in (("seg_aorta", "seg"), ("policy", "policy"), ("source", "source")):
            if nid in nets:
                cfg[key] = self.selected.get(nid)
        return json.dumps(cfg, sort_keys=True)

    def ml_load(self):
        """LOAD the selected networks and image source in the ML server (background, again if the choice changes)."""
        if self.ctrl().get("client") != "ml" or not self.ml.connected:
            return
        if self.ml_loading:
            return                                   # the loading thread checks the choice again at the end
        if self.ml_state == "ready" and self.ml_key == self.ml_request_cfg():
            return
        self.ml_loading = True

        def work():
            while True:
                key = self.ml_request_cfg()
                self.ml_state, self.ml_info = "loading", "loading..."
                self.log("ML: loading the networks and the image source")
                reply = self.ml.request("LOAD " + key, timeout=300) or "ERROR no ML server"
                ok = reply.startswith("OK")
                self.ml_key = key if ok else None
                self.ml_state, self.ml_info = ("ready" if ok else "error"), reply[3:] if ok else reply[6:]
                self.log(f"ML: {self.ml_info}", "info" if ok else "bad")
                if not (self.ctrl().get("client") == "ml" and self.cpp_state == "Z_FORCE_CONTROL") \
                        or key == self.ml_request_cfg():
                    break
            self.ml_loading = False
        threading.Thread(target=work, daemon=True).start()

    def ml_watch(self):
        """Episode recording: the ML server shows the newest frame written by the C++, segmented (display only)."""
        if not self.ml.connected or self.ml_loading:
            return
        cfg = {"host_root": ROOT, "folder": os.path.join(self.datasets_dir, self.dataset, "image"),
               "seg": self.selected.get("seg_aorta"),
               "seg_model": self.networks.get("seg_aorta", {}).get("model", "HarDMSEG")}
        self.ml_loading = True

        def work():
            self.ml_state, self.ml_info = "loading", "loading..."
            reply = self.ml.request("WATCH " + json.dumps(cfg), timeout=300) or "ERROR no ML server"
            ok = reply.startswith("OK")
            self.ml_state, self.ml_info = ("watching" if ok else "error"), reply[3:] if ok else reply[6:]
            self.ml_key = None
            self.log(f"ML: {self.ml_info}" if ok else f"ML (live segmentation): {self.ml_info}", "info" if ok else "warn")
            self.ml_loading = False
        threading.Thread(target=work, daemon=True).start()

    def on_ml_connect(self):
        if self.cpp_state == "REGISTER_EPISODE":
            self.ml_watch()
        elif self.cpp_state == "Z_FORCE_CONTROL" and not self.loop_active:
            self.ml_load()

    def ml_release(self):
        """Back in START: free the image source (the C++ recorder may need the capture card)."""
        if self.ml_state == "off" or not self.ml.connected:
            self.ml_state, self.ml_key = "off", None
            return
        self.ml_state, self.ml_key, self.ml_info = "off", None, ""
        threading.Thread(target=lambda: self.ml.request("UNLOAD", 10), daemon=True).start()

    def on_ml_disconnect(self):
        self.log("ML server disconnected", "warn")
        self.ml_state, self.ml_key, self.ml_info = "off", None, ""
        if self.loop_active and self.ctrl().get("client") == "ml":
            self.log("Policy run stopped: no ML server", "bad")
            self.send("QUIT")

    def ml_fail(self, reply):
        self.log(f"ML step failed ({reply or 'no answer'}): run stopped", "bad")
        self.send("QUIT")

    def _wait_until(self, t):
        d = t - time.time()
        if d > 0:
            time.sleep(d)

    def _loop_ok(self):
        return self.loop_active and not self.paused and self.cpp_state == "Z_FORCE_CONTROL"

    def _ml_step(self):
        """Policy controller: one STEP to the ML server for every ROBOT line, the action as TARGET (<= loop_hz)."""
        v = self.robot_vals
        if self.pending_tare:
            self._wait_until(self.next_send)
            self.pending_tare = False
            self.next_send = time.time() + 1.0 / self.loop_hz
            self.link.send("TARE")
            return
        if not self.ml_begun:
            if not self.pose0:
                return self.ml_fail("no initial pose")
            r = self.ml.request("BEGIN " + "".join(f"{x:.6f};" for x in self.pose0), 5)
            if r != "OK":
                return self.ml_fail(r)
            self.ml_begun = True
            self.result = None
        r = self.ml.request("STEP " + "".join(f"{x:.6f};" for x in v), 3)
        if not r or not r.startswith("ACTION "):
            return self.ml_fail(r)
        try:
            a = [float(x) for x in r[7:].split(";")]
            x, y, z, fz, diam, ms, nok, done = a[0], a[1], a[2], a[3], a[4], a[5], int(a[6]), bool(a[7])
        except (IndexError, ValueError):
            return self.ml_fail(r)
        self.ml_last = {"diameter": diam, "ms": ms, "frames_ok": nok, "done": done}
        # safety: x, y inside the box, |fz| <= force_max (z comes from the force PID of the C++)
        bx, by = self.box["x"], self.box["y"]
        cx, cy = min(max(x, bx[0]), bx[1]), min(max(y, by[0]), by[1])
        if (cx, cy) != (x, y) and not getattr(self, "_clip_warned", False):
            self._clip_warned = True
            self.log(f"Policy target outside the safety box: clipped to x={cx:.3f} y={cy:.3f}", "warn")
        fz = min(max(fz, -self.fz_max), self.fz_max)
        self._wait_until(self.next_send)
        if not self._loop_ok():
            if self.paused and self.cpp_state == "Z_FORCE_CONTROL":
                self.awaiting_reply = True           # answered after RESUME
            return
        if done:
            secs = time.time() - (self.t_run or time.time())
            self.result = f"Aorta found: mean diameter {diam:.1f} mm in {secs:.1f} s"
            self.log(self.result)
            self.send("QUIT")
            return
        self.next_send = time.time() + 1.0 / self.loop_hz
        self.sends.append(time.time())
        self.link.send(f"TARGET {cx:.4f};{cy:.4f};{z:.4f};{fz:.2f}")

    def _force_loop(self):
        """Answers every ROBOT line of the loop with one command, at most loop_hz."""
        while True:
            time.sleep(0.003)
            if not (self.awaiting_reply and self.loop_active and not self.paused and self.cpp_state == "Z_FORCE_CONTROL"):
                continue
            if self.ctrl().get("client") == "ml":
                self.awaiting_reply = False
                try:
                    self._ml_step()
                except Exception as e:                 # never leave the loop thread
                    self.ml_fail(f"{type(e).__name__}: {e}")
                continue
            now = time.time()
            if now < self.next_send:
                continue
            self.next_send = now + 1.0 / self.loop_hz
            self.awaiting_reply = False
            if self.pending_tare:
                self.pending_tare = False
                self.link.send("TARE")
                continue
            x, y = self.hold if self.hold else self.tip[0:2]
            z = self.tip[2] if self.tip else 0.0
            self.sends.append(now)
            self.link.send(f"TARGET {x:.4f};{y:.4f};{z:.4f};{self.fz_target:.2f}")

    # -------------------------------------------------------------- actions
    def action(self, a):
        name = a.get("name")
        busy = self.phase() not in (OFFLINE, IDLE, READY)

        if name in ("device_start", "device_stop", "device_action"):
            dev = self.devices.get(a.get("device"))
            if not dev:
                return {"ok": False, "msg": "unknown device"}
            if name == "device_start":
                off = [] if dev.sim and not self.mock else \
                    [self.devices[r].name for r in dev.requires if r in self.devices and self.devices[r].state != "on"]
                if off:
                    return {"ok": False, "msg": f"{dev.name} needs {', '.join(off)} on first"}
                self.log(f"{dev.name}: start")
                dev.start()
                return {"ok": True}
            if name == "device_stop":
                users = [d for d in self.devices.values() if dev.id in d.requires and d.state in ("on", "starting")]
                if users:
                    return {"ok": False, "msg": f"Stop first: {', '.join(d.name for d in users)}"}
                if dev.id == "kinova" and self.cpp_state not in (None, "START"):
                    self.send("QUIT")
                if dev.id == "ml" and self.loop_active and self.ctrl().get("client") == "ml":
                    return {"ok": False, "msg": "STOP the policy run first"}
                self.log(f"{dev.name}: stop")
                dev.stop()
                return {"ok": True}
            label = a.get("action")
            act = next((x for x in dev.actions if x["label"] == label), None)
            if act and act["cmd"] == "@ft_live":                 # handled by the panel itself
                if self.ft_live.on:
                    self.ft_live.stop()
                elif dev.state != "on":
                    return {"ok": False, "msg": f"Start the {dev.name} first"}
                else:
                    self.ft_live.start()
                return {"ok": True}
            if dev.sim:
                self.log(f"{dev.name}: {label} (simulated, nothing run)")
                return {"ok": True}
            return {"ok": True} if dev.real_action(label) else {"ok": False, "msg": f"{dev.name} is busy"}

        if name == "select_app":
            if busy:
                return {"ok": False, "msg": "STOP the current run before changing mode"}
            if a.get("app") not in self.apps:
                return {"ok": False, "msg": "unknown mode"}
            self.app = a["app"]
            ctrls = self.apps[self.app].get("controllers", {})
            self.controller = next(iter(ctrls)) if ctrls else None
            self.log(f"Mode: {self.apps[self.app]['label']}")
            return {"ok": True}

        if name == "options":
            if "fz" in a:                                   # allowed while running
                try:
                    fz = float(a["fz"])
                except (TypeError, ValueError):
                    return {"ok": False, "msg": "target force: not a number"}
                self.fz_target = min(max(fz, 0.0), self.fz_max)
                self.log(f"Target force {self.fz_target:.1f} N")
            locked = self.phase() not in (OFFLINE, IDLE, READY, HAND)      # options can change until START
            display_only = self.cpp_state == "REGISTER_EPISODE" and set(a) <= {"name", "phantom", "network", "path"}
            if locked and not display_only and any(k in a for k in ("phantom", "controller", "network", "samples")):
                return {"ok": False, "msg": "Not while running"}
            if busy and "dataset" in a:
                return {"ok": False, "msg": "The dataset is already open: STOP to change its name"}
            if "phantom" in a:
                self.phantom = bool(a["phantom"])
                self.apply_defaults()
                self.log("Phantom" if self.phantom else "Patient")
            if "controller" in a and self.app and a["controller"] in self.apps[self.app].get("controllers", {}):
                self.controller = a["controller"]
                self.log(f"Controller: {self.apps[self.app]['controllers'][self.controller]['label']}")
            if "network" in a:
                nid, path = a["network"], a.get("path")
                if nid in self.networks and path in [c["path"] for c in self.choices[nid]["list"]]:
                    self.selected[nid] = path
                    self.user_picked.add(nid)
                    self.log(f"{self.networks[nid]['label']}: {self.checkpoint_label(path)}")
            if "dataset" in a:
                self.dataset = str(a["dataset"]).strip()
            if "samples" in a:
                try:
                    self.samples = max(0, int(a["samples"]))
                except (TypeError, ValueError):
                    return {"ok": False, "msg": "samples: not a number"}
            if self.phase() == HAND and self.cpp_state == "Z_FORCE_CONTROL" and \
                    any(k in a for k in ("phantom", "controller", "network")):
                self.ml_load()                               # networks changed during hand guidance
            if self.cpp_state == "REGISTER_EPISODE" and any(k in a for k in ("phantom", "network")):
                self.ml_watch()
            return {"ok": True}

        if name == "rescan":
            self.scan_networks()
            self.log("Checkpoints reloaded")
            return {"ok": True}

        if name == "hand_guidance":
            if self.phase() != READY:
                return {"ok": False, "msg": "Choose a mode first (with the state machine in START)"}
            missing = self.missing_devices(self.app)
            if missing:
                return {"ok": False, "msg": "Start first: " + ", ".join(missing)}
            if self.app == "REGISTER":
                if not re.fullmatch(r"[A-Za-z0-9_.-]{1,80}", self.dataset or ""):
                    return {"ok": False, "msg": "Dataset name: letters, digits, _ . - only"}
                if not self.mock and os.path.exists(os.path.join(self.datasets_dir, self.dataset)):
                    return {"ok": False, "msg": f"Dataset '{self.dataset}' exists (the C++ would delete its images): choose another name"}
                self.send(f"REGISTER {self.dataset}")
            else:
                todo = self.ctrl().get("todo")
                if todo:
                    return {"ok": False, "msg": todo}
                self.hold = self.pose0 = None
                self.result = None
                self.send("FORCE")
                self.ml_load()
            return {"ok": True}

        if name == "start":
            ph = self.phase()
            if ph != HAND:
                return {"ok": False, "msg": "First HAND GUIDANCE"}
            if self.cpp_state == "REGISTER_EPISODE":
                self.send(f"RECORD {self.samples}")
                return {"ok": True}
            ctrl = self.ctrl()
            if ctrl.get("todo"):
                return {"ok": False, "msg": ctrl["todo"]}
            if ctrl.get("client") == "ml":
                if not self.ml.connected:
                    return {"ok": False, "msg": "ML server not connected: start it in Devices"}
                if self.ml_state != "ready":
                    return {"ok": False, "msg": "Networks not loaded yet" if self.ml_state == "loading" else f"ML: {self.ml_info}"}
                self._clip_warned = False
            self.run_sent = True
            self.send("RUN")
            return {"ok": True}

        if name == "save":
            if self.phase() != RECORDING:
                return {"ok": False, "msg": "Not recording"}
            self.send("STOP_RECORD")
            return {"ok": True}

        if name == "pause":
            if self.phase() in (RUNNING, PAUSED):
                self.paused = not self.paused
                self.log("Paused: robot holds its pose" if self.paused else "Resumed")
            return {"ok": True}

        if name == "tare":
            if self.ft_live.on and self.phase() not in (RUNNING, PAUSED):
                self.ft_live.retare = True
                return {"ok": True}
            if self.phase() in (RUNNING, PAUSED):
                self.pending_tare = True
                self.log("F/T tare at the next step")
                return {"ok": True}
            return {"ok": False, "msg": "Tare is done by the C++ when force control starts"}

        if name in ("stop", "quit"):
            if self.cpp_state not in (None, "START"):
                self.log("STOP: back to START" if name == "stop" else "Closing the run", "bad" if name == "stop" else "info")
                self.send("QUIT")
            elif name == "quit":
                self.app = None
            elif name == "stop":
                self.log("STOP (nothing running)")
            return {"ok": True}

        return {"ok": False, "msg": f"unknown action: {name}"}

    # ---------------------------------------------------------------- state
    def tick(self):
        for d in self.devices.values():
            if d.sim:
                d.mock_tick()

    def slow_tick(self):
        for d in self.devices.values():
            if not d.sim:
                d.real_tick()

    def box_status(self):
        if not self.tip:
            return None
        margins = []
        for i, k in enumerate("xyz"):
            lo, hi = self.box[k]
            margins.append(min(self.tip[i] - lo, hi - self.tip[i]))
        m = min(margins)
        return {"margin": m, "axis": "xyz"[margins.index(m)], "level": "bad" if m < 0 else "warn" if m < 0.02 else "ok"}

    def force_view(self, ph, fsince):
        """Force loop: the compensated wrench of the C++ (ROBOT lines). Otherwise the live view of the sensor, if on."""
        if ph in (RUNNING, PAUSED) or not self.ft_live.on:
            return {"wrench": self.wrench if ph in (RUNNING, PAUSED) else None, "live": None}
        new = [list(x[:4]) for x in list(self.ft_live.samples) if x[0] > fsince][-400:]
        last = self.ft_live.samples[-1] if self.ft_live.samples else None
        return {"wrench": list(last[1:4]) if last else None, "live": new, "live_hz": self.ft_live.hz}

    def loop_rate(self):
        t = [x for x in self.sends if time.time() - x < 5.0]
        return (len(t) - 1) / (t[-1] - t[0]) if len(t) >= 3 and t[-1] > t[0] else None

    def echo_jpeg(self, raw=False):
        name = os.path.join(self.ml_cfg.get("frames", "/dev/shm"), "aurovas_echo_raw.jpg" if raw else "aurovas_echo.jpg")
        try:
            with open(name, "rb") as f:
                return f.read()
        except OSError:
            return None

    def snapshot(self, since, fsince=0.0):
        with self.lock:
            lines = [l for l in self._log if l["id"] > since]
            fresh = self.tip is not None and time.time() - self.t_pose < 1.5
        ph = self.phase()
        return {
            "mock": self.mock,
            "time": time.time(),
            "phase": ph,
            "cpp_state": self.cpp_state,
            "hint": self.hint(),
            "app": self.app,
            "apps": {k: {"label": v["label"], "needs": v["needs"], "networks": v.get("networks", []),
                         "controllers": {c: {"label": cv["label"], "networks": cv.get("networks", []),
                                             "client": cv.get("client"), "todo": cv.get("todo"),
                                             "ready": not cv.get("todo") and (cv.get("client") == "panel" or (
                                                 self.ml.connected and (self.controller != c or self.ml_state != "error")))}
                                         for c, cv in v.get("controllers", {}).items()}}
                     for k, v in self.apps.items()},
            "controller": self.controller,
            "phantom": self.phantom,
            "dataset": self.dataset,
            "samples": self.samples,
            "fz_target": self.fz_target,
            "fz_max": self.fz_max,
            "loop_hz": self.loop_hz,
            "networks": {nid: {"label": n["label"], "choices": self.choices[nid]["list"],
                               "source": self.choices[nid]["source"], "selected": self.selected.get(nid)}
                         for nid, n in self.networks.items()},
            "run_time": (time.time() - self.t_run) if self.t_run and ph in (RUNNING, PAUSED, RECORDING) else None,
            "devices": [d.as_dict() for d in self.devices.values()],
            "robot": {"tip": self.tip if fresh else None, "box": self.box,
                      "box_status": self.box_status() if fresh else None},
            "force": self.force_view(ph, fsince),
            "echo": {"source": "mock" if self.mock else "ml" if self.ml_state in ("loading", "ready", "watching") else "none",
                     "online": bool(self.devices.get("echo") and self.devices["echo"].state == "on")
                               or self.ml_state in ("loading", "ready", "watching")},
            "ml": {"connected": self.ml.connected, "state": self.ml_state, "info": self.ml_info,
                   "last": self.ml_last if ph in (RUNNING, PAUSED) else None,
                   "need": int(self.ml_cfg.get("params", {}).get("frames_to_success", 10))},
            "loop": {"hz": self.loop_rate() if ph in (RUNNING, PAUSED) else None},
            "result": self.result,
            "log": lines,
        }


def make_handler(panel):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _send(self, code, body, ctype):
            data = body.encode() if isinstance(body, str) else body
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            url = urlparse(self.path)
            if url.path in ("/", "/index.html"):
                with open(os.path.join(HERE, "index.html"), "rb") as f:
                    self._send(200, f.read(), "text/html; charset=utf-8")
            elif url.path == "/api/echo.jpg":
                data = panel.echo_jpeg(raw="raw=1" in (url.query or ""))
                if data is None:
                    self._send(404, "no image", "text/plain")
                else:
                    self._send(200, data, "image/jpeg")
            elif url.path == "/api/state":
                q = parse_qs(url.query)
                since = int(q.get("since", ["0"])[0])
                fsince = float(q.get("fsince", ["0"])[0])
                self._send(200, json.dumps(panel.snapshot(since, fsince)), "application/json")
            else:
                self._send(404, "not found", "text/plain")

        def do_POST(self):
            if self.path != "/api/action":
                return self._send(404, "not found", "text/plain")
            n = int(self.headers.get("Content-Length", 0))
            try:
                res = panel.action(json.loads(self.rfile.read(n) or b"{}"))
            except Exception as e:  # keep the panel alive whatever the request
                res = {"ok": False, "msg": f"error: {e}"}
            if not res.get("ok") and res.get("msg"):
                panel.log(res["msg"], "warn")
            self._send(200, json.dumps(res), "application/json")

    return Handler


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--real", action="store_true", help="run the device commands and connect to the C++ (default: simulation)")
    ap.add_argument("--host", default="127.0.0.1", help="0.0.0.0 to open the panel from other computers")
    ap.add_argument("--port", type=int, default=8095)
    ap.add_argument("--sim-robot", action="store_true", help="with --real: Kinova and F/T simulated, the rest real")
    ap.add_argument("--config", default=os.path.join(HERE, "devices.json"))
    args = ap.parse_args()

    with open(args.config) as f:
        cfg = json.load(f)
    panel = Panel(cfg, mock=not args.real, sim_robot=args.sim_robot)

    def loop():
        n = 0
        while True:
            time.sleep(0.05)
            panel.tick()
            n += 1
            if n % 40 == 0:      # ~2 s
                panel.slow_tick()

    panel.slow_tick()
    threading.Thread(target=loop, daemon=True).start()
    def interrupt(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupt)      # aurovas-panel.sh stop: leave cleanly (QUIT to the C++)
    signal.signal(signal.SIGINT, interrupt)       # also when started in the background (SIGINT ignored there)

    srv = ThreadingHTTPServer((args.host, args.port), make_handler(panel))
    mode = "simulation" if not args.real else "real, simulated robot" if args.sim_robot else "real"
    print(f"Aurovas panel on http://{args.host}:{args.port} ({mode})", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if panel.cpp_state not in (None, "START"):
            panel.link.send("QUIT")


if __name__ == "__main__":
    main()
