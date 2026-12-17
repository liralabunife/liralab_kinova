#!/usr/bin/env python3
"""Aurovas web panel: devices (Docker, Kinova, F/T, ...), the C++ state machine, force, robot.

Standard library only. Serves index.html and a small JSON API:
  GET  /api/state?since=<log id>   panel state + new log lines
  POST /api/action {"name": ..., ...}

The panel is the client of liralab_state_machine (TCP, see PROTOCOL.md) and answers its lock-step force loop:
  Constant force  TARGET x0;y0;z;fz at loop_hz, x0/y0 = where the probe was at START, fz = target force on the page
  Policy (IL)     one STEP to the ML server (ml/ml_server.py, TCP 5027: segmentation + ACT or diffusion) per loop step, its
                  action is sent as TARGET (at most loop_hz); the run ends when the aorta is found

  python3 panel/panel.py                         # simulation (a fake state machine), http://127.0.0.1:8095
  python3 panel/panel.py --real --host 0.0.0.0   # on the Jetson: runs the device commands of devices.json
  python3 panel/panel.py --real --sim-robot      # real Docker and ML, simulated Kinova, F/T, ultrasound (no robot)
"""

import argparse
import csv
import glob
import html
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
import zipfile
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

from runlog import NAME_RE, DailyLog, RunLog, code_version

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
MANUAL = "MANUAL"              # arm only: joints, hand guidance (wrist button), points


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
    value = raw * scale / 2^15 - scale - tare, Fx and Tx sign inverted. Tare = mean of the first 0.3 s.
    No gravity compensation of the probe (the C++ does it with the robot pose)."""

    def __init__(self, panel, cfg):
        self.panel = panel
        self.iface = cfg.get("interface", "pcan0")
        self.scales = [float(x) for x in cfg.get("scales", [1566, 1776, 2122, 37, 37, 23])]
        self.on = False
        self.samples = deque(maxlen=3000)        # (t, fx, fy, fz, tx, ty, tz)
        self.hz = None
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


class EchoPreview:
    """Raw ultrasound image while nobody else uses the capture card: echo_preview.py in the aurovas container.
    The C++ recorder and the ML server open the card themselves, so stop() must come before them."""
    RUN = "/dev/shm/aurovas_preview.run"
    OUT = "/dev/shm/aurovas_echo_preview.jpg"
    CMD = ["docker", "exec", "aurovas", "python3", "/root/ws/src/liralab_kinova/panel/echo_preview.py"]

    def __init__(self, panel):
        self.panel = panel
        self.proc = None
        self.lock = threading.Lock()
        self.hold = 0.0                  # not started again before this time
        self.viewer = 0.0                # last time a page asked for the state
        if not panel.mock:
            threading.Thread(target=self._loop, daemon=True).start()

    def wanted(self):
        p = self.panel
        on = all(d in p.devices and p.devices[d].state == "on" and not p.devices[d].sim for d in ("docker", "echo"))
        ml_run = p.ctrl().get("client") == "ml" and p.cpp_state in ("Z_FORCE_CONTROL", "RECOVERY")
        return (on and time.time() - self.viewer < 5 and p.cpp_state != "REGISTER_EPISODE" and not ml_run
                and p.ml_state not in ("loading", "ready", "watching"))

    def _touch(self):
        with open(self.RUN, "w"):
            pass

    def _loop(self):
        while True:
            time.sleep(0.5)
            try:
                with self.lock:
                    running = self.proc is not None and self.proc.poll() is None
                    if not self.wanted() or time.time() < self.hold:
                        if running:
                            self._end()
                        continue
                    self._touch()
                    if not running:
                        self.hold = time.time() + 3 if self.proc is not None else 0.0      # it ended by itself: wait a little
                        self.proc = None if self.hold else subprocess.Popen(
                            self.CMD, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
            except OSError as e:
                self.panel.log(f"Ultrasound preview: {e}", "warn")
                self.hold = time.time() + 30

    def _end(self):
        try:
            os.remove(self.RUN)
        except OSError:
            pass
        if self.proc is None:
            return True
        try:
            self.proc.wait(4)
        except subprocess.TimeoutExpired:
            return False
        self.proc = None
        return True

    def stop(self):
        """Frees the capture card. False if the preview did not end."""
        with self.lock:
            self.hold = time.time() + 5
            return self._end()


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
        self.q = [0.0, 15.0, 180.0, -130.0, 0.0, 55.0, 90.0]
        self.goal, self.speed, self.hand = None, 10.0, False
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
            if self.state == "MANUAL":
                if self.hand:
                    self.q = [a + random.gauss(0, 2) * dt for a in self.q]
                elif self.goal:
                    d = [(g - a + 180) % 360 - 180 for g, a in zip(self.goal, self.q)]
                    big = max(abs(x) for x in d)
                    k = min(1.0, self.speed / 1.5 * dt / big) if big > 0 else 1.0
                    self.q = [(a + x * k + 180) % 360 - 180 for a, x in zip(self.q, d)]
                    if k >= 1.0:
                        self.goal = None
                        self._emit("INFO Move done")
                self._emit("JOINTS " + "".join(f"{a:.6f};" for a in self.q) + f"{int(self.goal is not None)};{int(self.hand)};0;")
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
                self.loop = self.recording = self.hand = False
                self.goal = None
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
            elif cmd == "MANUAL":
                self._set_state("MANUAL", "Manual control: JOG, MOVE, HAND ON (wrist button), QUIT to leave")
            else:
                self._emit(f"ERROR unknown command in START: {cmd}")
        elif s == "MANUAL":
            if cmd == "HAND":
                self.hand, self.goal = arg == "ON", None
                self._emit("INFO Hand guidance " + ("on: hold the button on the wrist and move the arm" if self.hand
                                                    else "off: the arm holds this pose"))
            elif cmd == "HALT":
                self.goal = None
                self._emit("INFO Move stopped")
            elif cmd == "CLEAR_FAULTS":
                self._emit("INFO Faults cleared")
            elif cmd in ("JOG", "MOVE"):
                v = [float(x) for x in arg.split(";") if x]
                if self.hand or self.goal:
                    self._emit(f"ERROR {cmd} refused: " + ("hand guidance is on" if self.hand else "a move is running"))
                    return True
                self.speed = v[-1]
                if cmd == "JOG":
                    goal = list(self.q)
                    goal[int(v[0]) - 1] += v[1]
                else:
                    goal = v[:7]
                self.goal = goal
            else:
                self._emit(f"ERROR unknown command in MANUAL: {cmd}")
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
        # record of the runs on disk (runlog.py): one folder per force-control run, the panel log by day
        self.runs_dir = os.path.normpath(expand(cfg.get("runs_dir", "{repo}/../runs")))
        self.daily = None if mock else DailyLog(os.path.join(self.runs_dir, "panel_log"))
        self.run_name = ""                # name given on the page (optional): runs/<date_time>_<name>
        self.runlog = None
        self.run_outcome = None           # first cause of the end of the run
        self.last_run = None              # folder name of the latest saved run

        # selection on the page
        self.app = None
        self.controller = None
        self.phantom = True
        self.selected, self.user_picked, self.choices = {}, set(), {}
        self.dataset = self.new_dataset_name()
        self.samples = 0
        self.fz_target = float(cfg.get("force_target", 5.0))     # N of push, positive; the sensor reads a push as Fz < 0

        # manual control of the arm (Kinova card)
        self.man_cfg = cfg.get("manual", {})
        self.speed = float(self.man_cfg.get("speed", 10))
        self.points_file = os.path.normpath(expand(self.man_cfg.get("points", "{root}/kinova_points.json")))
        if self.sim_robot:                            # never mix simulated points with the real ones
            self.points_file = re.sub(r"(\.json)?$", "_sim.json", self.points_file, count=1)
        self.points = self.load_points()
        self.joints = None                            # {"q": [deg x7], "moving", "hand", "fault"} of the last JOINTS line
        self.t_joints = 0.0

        # what the state machine is doing
        self.cpp_state = None
        self.run_sent = False
        self.loop_active = False
        self.recording = False
        self.paused = False
        self.stopping = False            # STOP sent: back to IDLE (no mode chosen) when the C++ is in START
        self.t_run = None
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
        self.found, self.found_jpg = None, None      # results of the last run that found the aorta, and its image
        self.path, self.path_id = [], 1              # positions [x, y, z] of the current phase (drawn by the page), new id = new path
        self.steps = []                              # policy run: (time, diameter, pose + wrench) of every step

        self.scan_networks()
        self.link = (FakeStateMachine(self) if self.sim_robot
                     else CppLink(self, cpp.get("host", "127.0.0.1"), int(cpp.get("port", 5026))))
        self.ml = MlLink(self, self.ml_cfg.get("host", "127.0.0.1"), int(self.ml_cfg.get("port", 5027)))
        self.ft_live = FtLive(self, cfg.get("ft_live", {}))
        self._rec_cache = {}
        self._run_cache = {}
        self._rec_last = (None, -1)
        self.preview = EchoPreview(self)
        threading.Thread(target=self._force_loop, daemon=True).start()
        self.log("Panel started" + (" in simulation" if mock else " with simulated Kinova and F/T" if sim_robot else ""))

    # ------------------------------------------------------------------ log
    def log(self, text, level="info"):
        with self.lock:
            self._log_id += 1
            self._log.append({"id": self._log_id, "t": time.strftime("%H:%M:%S"), "text": text, "level": level})
            t = time.time()
            if self.daily:
                self.daily.write(t, level, text)
            if self.runlog:
                self.runlog.log(t, level, text)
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
            if "choices" in net:                              # fixed list (sampler of the diffusion policies)
                items = [{"path": c["path"], "label": c["label"]} for c in net["choices"]]
                self.choices[nid] = {"list": items, "source": "fixed"}
                if self.selected.get(nid) not in [c["path"] for c in items]:
                    self.selected.pop(nid, None)
                    self.user_picked.discard(nid)
                continue
            pats = net.get("glob", [])
            pats = [pats] if isinstance(pats, str) else pats
            paths = [] if self.mock else sorted({p for g in pats for p in glob.glob(expand(g), recursive=True)})
            source = "disk"
            if not paths and self.mock:                       # example names only in simulation: never for the real robot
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
        if s == "MANUAL":
            return MANUAL
        return OFFLINE

    def ctrl(self):
        """Config of the selected force-control controller (or {})."""
        if self.app != "FORCE" or not self.controller:
            return {}
        return self.apps["FORCE"].get("controllers", {}).get(self.controller, {})

    def missing_networks(self):
        """Labels of the networks of the selected controller without a checkpoint on the disk."""
        return [self.networks[n]["label"] for n in self.ctrl().get("networks", [])
                if self.ctrl().get("client") == "ml" and not self.selected.get(n)]

    def missing_devices(self, app):
        needs = list(self.apps[app]["needs"]) + (self.ctrl().get("needs", []) if app == "FORCE" else [])
        return [self.devices[d].name for d in needs if d in self.devices and self.devices[d].state != "on"]

    def hint(self):
        ph = self.phase()
        if self.stopping:
            return "Stopping..."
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
        if ph == MANUAL:
            j = self.joints or {}
            if j.get("fault"):
                return "Kinova in fault: Clear fault in the Kinova card"
            if j.get("hand"):
                return "Hold the wrist button and move the arm"
            return "Arm moving: STOP to stop it" if j.get("moving") else \
                "Manual control of the Kinova"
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
                if len(v) >= 15 and not self.loop_active and self.cpp_state == "Z_FORCE_CONTROL":
                    self.new_path()                          # force control starts here
                self.add_path(v[0:3])
                if len(v) >= 15:
                    self.wrench = v[12:15]
                    self.robot_vals = v[0:15]
                    if self.cpp_state == "Z_FORCE_CONTROL":
                        if not self.loop_active:
                            self.loop_active = True
                            self.t_run = time.time()
                            self.run_begin()
                            self.log(f"Force loop running at {self.loop_hz:g} Hz, holding x={self.hold[0]:.3f} y={self.hold[1]:.3f}"
                                     if self.hold else "Force loop running")
                        self.awaiting_reply = True
                elif not self.loop_active:
                    self.hold = (v[0], v[1])      # latest pose before the loop: where the probe is held
                    self.pose0 = v[0:12]
            return
        if kind == "JOINTS":
            try:
                v = [float(x) for x in rest.split(";") if x]
            except ValueError:
                return
            if len(v) >= 10:
                self.joints = {"q": v[0:7], "moving": bool(v[7]), "hand": bool(v[8]), "fault": bool(v[9])}
                self.t_joints = time.time()
            return
        if kind == "STATE":
            self.joints = None
            prev, self.cpp_state = self.cpp_state, rest
            if rest in ("REGISTER_EPISODE", "MANUAL") or (rest == "Z_FORCE_CONTROL" and prev != "RECOVERY"):
                self.new_path()                              # in START the last path stays
            if rest in ("START", "EXIT"):
                if self.stopping:
                    self.app, self.controller = None, None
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
                self.new_path()
            return
        if kind == "ERROR":
            self.log("C++: " + rest, "warn")
            return
        self.log(f"C++: {line}")

    def new_path(self):
        self.path, self.path_id = [], self.path_id + 1

    def add_path(self, p):
        if self.path and math.dist(p, self.path[-1]) < 0.0003:        # still: nothing to draw
            return
        self.path.append([round(x, 5) for x in p])
        if len(self.path) > 4000:                                     # long hand guidance: half of the points is enough
            self.path, self.path_id = self.path[::2], self.path_id + 1

    def path_view(self, known):
        """New points for a page that has 'known' = "id:count"."""
        pid, pts = self.path_id, self.path
        try:
            kid, n = (int(x) for x in known.split(":"))
        except ValueError:
            kid, n = 0, 0
        start = n if kid == pid and n <= len(pts) else 0
        return {"id": pid, "from": start, "pts": pts[start:]}

    def on_disconnect(self):
        if self.cpp_state is not None:
            self.log("State machine disconnected", "warn")
            self.set_outcome("state machine disconnected")
        self.cpp_state = None
        self.joints = None
        self.reset_run()
        self.ml_release()

    def reset_run(self):
        self.run_end()
        self.run_sent = self.loop_active = self.recording = self.paused = False
        self.awaiting_reply = self.stopping = False
        self.t_run = None
        self.wrench = None
        self.robot_vals = None
        self.ml_begun = False
        self.sends.clear()

    # ------------------------------------------------------------ run record
    def set_outcome(self, text):
        if self.runlog and not self.run_outcome:     # the first cause is the one that ended the run
            self.run_outcome = text

    def run_begin(self):
        """First step of the force loop: open runs/<date_time>_<name> (runlog.py)."""
        if self.mock or self.runlog:
            return
        ctrl = self.ctrl()
        nets = {}
        for nid in ctrl.get("networks", []):
            path = self.selected.get(nid)
            if nid == "sampler" and not self.checkpoint_label(self.selected.get("policy") or "").endswith("diffusion"):
                continue
            label = next((c["label"] for c in self.choices.get(nid, {}).get("list", []) if c["path"] == path), path)
            nets[nid] = {"label": label, "path": path}
        auto = ""
        if "policy" in nets:
            auto = self.checkpoint_label(nets["policy"]["path"] or "").replace(" · ", "_").replace(" ", "")
            if "sampler" in nets:
                auto += "_" + nets["sampler"]["path"]
        elif ctrl.get("client") == "panel":
            auto = f"constant_{self.fz_target:g}N"
        name = (self.run_name or auto or "run") + ("_sim" if self.sim_robot else "")
        info = {"name": self.run_name, "mode": self.apps["FORCE"]["label"] if self.app == "FORCE" else self.app,
                "controller": ctrl.get("label", self.controller), "subject": "Phantom" if self.phantom else "Patient",
                "simulated_robot": self.sim_robot, "loop_hz": self.loop_hz, "networks": nets,
                "ml_params": self.ml_cfg.get("params", {}) if ctrl.get("client") == "ml" else None,
                "ml_loaded": self.ml_info if ctrl.get("client") == "ml" else None,
                "push_target_N": self.fz_target if ctrl.get("client") == "panel" else None,
                "hold_xy": self.hold, "initial_pose": self.pose0, "code": code_version(REPO)}
        try:
            self.runlog = RunLog(self.runs_dir, name, info)
        except OSError as e:
            self.log(f"Test not saved ({e}): the run goes on", "warn")
            return
        self.run_outcome = None
        self.log(f"Saving the test in {self.runlog.folder}")

    def run_step(self, robot, target, sent, ml=None):
        if self.runlog and robot:
            try:
                self.runlog.step(robot, target, sent, ml)
            except (OSError, ValueError) as e:
                self.log(f"Test record stopped ({e}): the run goes on", "warn")
                self.runlog.closed = True

    def run_end(self):
        if not self.runlog:
            return
        rl, outcome = self.runlog, self.run_outcome or "ended (C++ back in START)"
        self.runlog, self.run_outcome = None, None
        try:
            rl.close(outcome)
        except OSError as e:
            self.log(f"Test record: {e}", "warn")
        self.last_run = rl.name
        self.log(f"Test saved: {rl.name} ({rl.steps} steps, {outcome})")

    # ------------------------------------------------------------------ ML
    def ml_request_cfg(self):
        ctrl = self.ctrl()
        nets = ctrl.get("networks", [])
        cfg = {"host_root": ROOT, "seg_model": self.networks.get("seg_aorta", {}).get("model", "HarDMSEG")}
        cfg.update(self.ml_cfg.get("params", {}))
        for nid, key in (("seg_aorta", "seg"), ("policy", "policy"), ("source", "source"), ("sampler", "sampler")):
            if nid in nets:
                cfg[key] = self.selected.get(nid)
        if "sampler" in cfg and not self.checkpoint_label(cfg.get("policy") or "").endswith("diffusion"):
            del cfg["sampler"]                               # ACT: no sampler, and no reload when it changes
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
                self.preview.stop()                  # the ML server opens the capture card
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
            self.set_outcome("ML server disconnected")
            self.send("QUIT")

    def ml_fail(self, reply):
        self.log(f"ML step failed ({reply or 'no answer'}): run stopped", "bad")
        self.set_outcome(f"ML error: {reply or 'no answer'}")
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
        if not self.ml_begun:
            if not self.pose0:
                return self.ml_fail("no initial pose")
            r = self.ml.request("BEGIN " + "".join(f"{x:.6f};" for x in self.pose0), 5)
            if r != "OK":
                return self.ml_fail(r)
            self.ml_begun = True
            self.result = None
            self.steps = []
        r = self.ml.request("STEP " + "".join(f"{x:.6f};" for x in v), 3)
        if not r or not r.startswith("ACTION "):
            return self.ml_fail(r)
        try:
            a = [float(x) for x in r[7:].split(";")]
            x, y, z, fz, diam, ms, nok, done = a[0], a[1], a[2], a[3], a[4], a[5], int(a[6]), bool(a[7])
        except (IndexError, ValueError):
            return self.ml_fail(r)
        self.steps.append((time.time(), a[8] if len(a) > 8 else diam, list(v)))
        self.ml_last = {"diameter": diam, "ms": ms, "frames_ok": nok, "done": done}
        ml = {"diameter": f"{a[8] if len(a) > 8 else diam:.2f}", "diameter_mean": f"{diam:.2f}" if done else "",
              "ms": f"{ms:.1f}", "frames_ok": nok, "done": int(done)}
        target = (x, y, z, fz)
        # The action goes to the C++ as it is, like liralab_lerobot_control.py -> main.cpp. The limits are the ones of those
        # files: +-12 N in the ML server (force_limit), the box in Robot::SetEquilibriumPose.
        self._wait_until(self.next_send)
        if not self._loop_ok():
            self.run_step(v, target, False, ml)           # paused or stopped: this action is not sent
            if self.paused and self.cpp_state == "Z_FORCE_CONTROL":
                self.awaiting_reply = True           # answered after RESUME
            return
        if done:
            self.run_step(v, target, False, ml)
            secs = time.time() - (self.t_run or time.time())
            self.result = f"Aorta found: mean diameter {diam:.1f} mm in {secs:.1f} s"
            self.set_outcome(self.result)
            self.log(self.result)
            rl = self.runlog                         # QUIT may close it before the report is made
            self.send("QUIT")                        # the arm first, then the report
            self.make_report(diam, secs)
            if rl and self.found:
                try:
                    rl.set_result(self.found)
                except OSError as e:
                    self.log(f"Test record: result not saved ({e})", "warn")
            return
        self.next_send = time.time() + 1.0 / self.loop_hz
        self.sends.append(time.time())
        self.run_step(v, target, True, ml)
        self.link.send(f"TARGET {x:.4f};{y:.4f};{z:.4f};{fz:.4f}")

    def make_report(self, diameter, secs):
        """Results window of the page: aorta found."""
        limit = float(self.ml_cfg.get("params", {}).get("min_diameter", 9.0))
        ok = [s for s in self.steps if s[1] > limit]             # the frames that make the mean diameter
        if not ok:
            return
        mean = lambda xs: sum(xs) / len(xs)
        end, start = self.steps[-1][2], self.steps[0][2]
        src = self.selected.get("source") or ""
        self.found_jpg = self.echo_jpeg_file()
        self.found = {
            "id": time.time(), "date": time.strftime("%d/%m/%Y %H:%M:%S"), "seconds": secs, "steps": len(self.steps),
            "diameter": diameter, "dmin": min(s[1] for s in ok), "dmax": max(s[1] for s in ok), "frames": len(ok),
            "push": mean([-s[2][14] for s in ok]), "push_max": max(-s[2][14] for s in self.steps),      # a push is Fz < 0
            "tip": end[0:3], "moved": [end[i] - start[i] for i in range(3)],
            "subject": "Phantom" if self.phantom else "Patient",
            "seg": self.checkpoint_label(self.selected.get("seg_aorta") or "?"),
            "policy": self.checkpoint_label(self.selected.get("policy") or "?"),
            "source": os.path.basename(src), "live": src.startswith("/dev/"), "image": self.found_jpg is not None,
            "t": [round(s[0] - self.steps[0][0], 2) for s in self.steps], "d": [round(s[1], 2) for s in self.steps], "limit": limit,
            "path": [[round(x, 5) for x in s[2][0:3]] for s in self.steps]}

    def echo_jpeg_file(self):
        """The newest segmented image of the ML server."""
        try:
            with open(os.path.join(self.ml_cfg.get("frames", "/dev/shm"), "aurovas_echo.jpg"), "rb") as f:
                return f.read()
        except OSError:
            return None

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
            x, y = self.hold if self.hold else self.tip[0:2]
            z = self.tip[2] if self.tip else 0.0
            self.sends.append(now)
            # Fz < 0 = the probe pushes (how the sensor is mounted; same sign as the recordings and the policy).
            # A positive target would lift the arm.
            self.run_step(self.robot_vals, (x, y, z, -self.fz_target), True)
            self.link.send(f"TARGET {x:.4f};{y:.4f};{z:.4f};{-self.fz_target:.2f}")

    # ------------------------------------------------------- manual control
    def load_points(self):
        try:
            with open(self.points_file) as f:
                return [p for p in json.load(f) if len(p["q"]) == 7]
        except FileNotFoundError:
            return []
        except (OSError, ValueError, KeyError, TypeError) as e:
            self.log(f"{self.points_file}: {e}. Kept as .bad", "bad")
            try:
                os.replace(self.points_file, self.points_file + ".bad")
            except OSError:
                pass
            return []

    def save_points(self):
        with open(self.points_file + ".tmp", "w") as f:
            json.dump(self.points, f, indent=1)
        os.replace(self.points_file + ".tmp", self.points_file)

    def wait_for(self, cond, timeout):
        t = time.time() + timeout
        while time.time() < t:
            if cond():
                return True
            time.sleep(0.02)
        return False

    def joints_fresh(self):
        return self.joints is not None and time.time() - self.t_joints < 1.0

    def manual_enter(self):
        """C++ in MANUAL with the joint angles arriving. Returns '' or the reason why not."""
        if self.phase() in (IDLE, READY):
            self.send("MANUAL")
            self.wait_for(lambda: self.cpp_state == "MANUAL", 3)
        if self.cpp_state is None:
            return "Start the Kinova first"
        if self.cpp_state != "MANUAL":
            return "Manual control not available: STOP the current run (or Build C++ if it is an old version)"
        return "" if self.wait_for(self.joints_fresh, 2) else "No joint angles from the Kinova"

    def manual_leave(self):
        """Back to START, before another mode."""
        if self.cpp_state != "MANUAL":
            return True
        self.send("QUIT")
        return self.wait_for(lambda: self.cpp_state == "START", 4)

    def manual_action(self, name, a):
        if name == "manual_speed":
            v = float(a.get("speed", 0))
            if v not in self.man_cfg.get("speeds", []):
                return {"ok": False, "msg": "unknown speed"}
            self.speed = v
            return {"ok": True}
        if name == "manual_point_del":
            i = int(a.get("i", -1))
            if not 0 <= i < len(self.points) or self.points[i]["name"] != a.get("label"):
                return {"ok": False, "msg": "The list of points has changed: try again"}
            self.log(f"Point '{self.points.pop(i)['name']}' deleted")
            self.save_points()
            return {"ok": True}
        if name == "manual_exit":
            return {"ok": True} if self.manual_leave() else {"ok": False, "msg": "The state machine did not go back to START"}

        # Motion commands never enter MANUAL by themselves: after a STOP a late click must not move the arm.
        if name in ("manual_jog", "manual_go") and self.cpp_state != "MANUAL":
            return {"ok": False, "msg": "Press Manual control first"}
        err = self.manual_enter()
        if err:
            return {"ok": False, "msg": err}
        j = self.joints or {}
        if name == "manual_enter":
            return {"ok": True}
        if name == "manual_hand":
            self.send("HAND ON" if a.get("on") else "HAND OFF")
            return {"ok": True}
        if name == "manual_clear":
            self.send("CLEAR_FAULTS")
            return {"ok": True}
        if name == "manual_point_save":
            if j.get("moving"):
                return {"ok": False, "msg": "The arm is moving: wait, then save the point"}
            label = str(a.get("label") or "").strip()[:30]
            if not label:
                n = len(self.points) + 1
                while any(p["name"] == f"P{n}" for p in self.points):
                    n += 1
                label = f"P{n}"
            if any(p["name"] == label for p in self.points):
                return {"ok": False, "msg": f"Point '{label}' exists: choose another name or delete it"}
            self.points.append({"name": label, "q": [round(x, 3) for x in j["q"]]})
            self.save_points()
            self.log(f"Point '{label}' saved")
            return {"ok": True}
        if j.get("hand"):
            return {"ok": False, "msg": "Turn hand guidance off first"}
        if j.get("moving"):
            return {"ok": False, "msg": "The arm is moving"}
        if name == "manual_jog":
            joint, deg = int(a.get("joint", 0)), float(a.get("deg", 0))
            if not 1 <= joint <= 7 or abs(deg) not in self.man_cfg.get("steps", []):
                return {"ok": False, "msg": "wrong joint or step"}
            self.send(f"JOG {joint};{deg:g};{self.speed:g}")
            return {"ok": True}
        if name == "manual_go":
            i = int(a.get("i", -1))
            if not 0 <= i < len(self.points) or self.points[i]["name"] != a.get("label"):
                return {"ok": False, "msg": "The list of points has changed: try again"}
            self.log(f"Kinova: to point '{self.points[i]['name']}'")
            self.send("MOVE " + "".join(f"{x:.3f};" for x in self.points[i]["q"]) + f"{self.speed:g}")
            return {"ok": True}
        return {"ok": False, "msg": f"unknown action: {name}"}

    # -------------------------------------------------------------- actions
    def action(self, a):
        name = a.get("name") or ""
        if name.startswith("manual_"):
            return self.manual_action(name, a)
        if name in ("select_app", "hand_guidance") and self.phase() == MANUAL:
            if (self.joints or {}).get("moving"):
                return {"ok": False, "msg": "The arm is moving: STOP it first"}
            if not self.manual_leave():
                return {"ok": False, "msg": "The state machine did not go back to START"}
        busy = self.phase() not in (OFFLINE, IDLE, READY, MANUAL)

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
                self.log(f"Target push {self.fz_target:.1f} N (Fz = {-self.fz_target:.1f})")
            locked = self.phase() not in (OFFLINE, IDLE, READY, HAND, MANUAL)      # options can change until START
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
                    label = next(c["label"] for c in self.choices[nid]["list"] if c["path"] == path)
                    self.log(f"{self.networks[nid]['label']}: {label}")
            if "dataset" in a:
                self.dataset = str(a["dataset"]).strip()
            if "run_name" in a:
                rn = str(a["run_name"]).strip()
                if not re.fullmatch(NAME_RE, rn):
                    return {"ok": False, "msg": "Test name: letters, digits, _ . - only (at most 60)"}
                if self.runlog:
                    return {"ok": False, "msg": "The test is being saved: change the name after it ends"}
                self.run_name = rn
                if rn:
                    self.log(f"Test name: {rn}")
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
                if not self.preview.stop():          # the C++ opens the capture card
                    return {"ok": False, "msg": "The ultrasound preview does not free the capture card: try again"}
                self.send(f"REGISTER {self.dataset}")
            else:
                todo = self.ctrl().get("todo")
                if todo:
                    return {"ok": False, "msg": todo}
                if "Segmentation" in self.missing_networks():     # without a policy: live segmentation only, START is refused
                    return {"ok": False, "msg": "No segmentation checkpoint: copy it, then press checkpoints"}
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
                if self.missing_networks():                  # also if the controller was changed during hand guidance
                    return {"ok": False, "msg": "No checkpoint for: " + ", ".join(self.missing_networks())}
                if self.ml_state != "ready":
                    return {"ok": False, "msg": "Networks not loaded yet" if self.ml_state == "loading" else f"ML: {self.ml_info}"}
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

        if name in ("stop", "quit"):
            if self.cpp_state not in (None, "START"):
                self.log("STOP: back to START" if name == "stop" else "Closing the run", "bad" if name == "stop" else "info")
                self.set_outcome("STOP pressed" if name == "stop" else "closed from the panel")
                self.stopping = name == "stop"
                self.send("QUIT")
            else:
                self.app, self.controller = None, None
                if name == "stop":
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

    # ----------------------------------------------------------- recordings
    def rec_dir(self, name):
        """Folder of a recording, None if the name is not one."""
        if not re.fullmatch(r"[A-Za-z0-9_.-]{1,80}", name or "") or name.startswith("."):
            return None
        d = os.path.join(self.datasets_dir, name)
        return d if os.path.isdir(d) else None

    @staticmethod
    def rec_images(d):
        try:
            idx = [int(e.name[4:-4]) for e in os.scandir(os.path.join(d, "image")) if re.fullmatch(r"img_\d+\.png", e.name)]
        except OSError:
            return []
        return sorted(idx)

    def rec_rows(self, name):
        with open(os.path.join(self.rec_dir(name), name + ".csv"), newline="") as f:
            return list(csv.DictReader(f))

    def recordings(self):
        out = []
        try:
            names = [e.name for e in os.scandir(self.datasets_dir) if e.is_dir() and self.rec_dir(e.name)]
        except OSError:
            names = []
        for name in names:
            d = self.rec_dir(name)
            active = self.cpp_state == "REGISTER_EPISODE" and name == self.dataset
            try:
                st = os.stat(os.path.join(d, name + ".csv"))
                key = (st.st_mtime, st.st_size)
            except OSError:
                st, key = None, None
            if active or name not in self._rec_cache or self._rec_cache[name][0] != key:
                samples, secs = 0, 0.0
                try:
                    rows = self.rec_rows(name)
                    samples, secs = len(rows), float(rows[-1]["timestamp"]) if rows else 0.0
                except (OSError, ValueError, KeyError, TypeError):
                    pass
                self._rec_cache[name] = (key, {"samples": samples, "seconds": secs, "images": len(self.rec_images(d))})
            t = st.st_mtime if st else os.stat(d).st_mtime
            out.append({"name": name, "t": t, "date": time.strftime("%d/%m/%Y %H:%M", time.localtime(t)), "active": active,
                        **self._rec_cache[name][1]})
        return {"folder": self.datasets_dir, "list": sorted(out, key=lambda r: -r["t"])}

    def rec_data(self, name):
        d = self.rec_dir(name)
        if not d:
            return None
        keys = {"t": "timestamp", "fx": "xForce", "fy": "yForce", "fz": "zForce", "x": "x", "y": "y", "z": "z"}
        data = {k: [] for k in keys}
        try:
            for r in self.rec_rows(name):
                vals = {k: float(r[c]) for k, c in keys.items()}
                for k, v in vals.items():
                    data[k].append(v if math.isfinite(v) else 0.0)
        except (OSError, ValueError, KeyError, TypeError):
            pass                                             # still being written or broken: what could be read
        return {"name": name, "path": d, "images": self.rec_images(d), **data}

    def rec_page(self, name):
        """The folder of a recording as a web page."""
        d, n = self.rec_dir(name), html.escape(name)
        csv_link = f'<a href="{n}.csv" download>{n}.csv</a> · ' if os.path.isfile(os.path.join(d, name + ".csv")) else ""
        imgs = "".join(f'<a href="image/img_{i}.png" target="_blank"><img loading="lazy" src="image/img_{i}.png"><br>img_{i}.png</a>'
                       for i in self.rec_images(d))
        return (f'<!doctype html><meta charset="utf-8"><title>{n}</title><style>body{{background:#111418;color:#e6e9ee;'
                'font:14px system-ui;margin:16px}a{color:#4c8dff;text-decoration:none}#g{display:grid;gap:10px;margin-top:14px;'
                'grid-template-columns:repeat(auto-fill,minmax(190px,1fr))}#g a{font-size:11px;color:#8b95a3}'
                '#g img{width:100%;aspect-ratio:765/475;background:#000;border-radius:6px}</style>'
                + f'<h3>{n}</h3><div>{csv_link}<a href="{n}.zip">download everything (.zip)</a></div>'
                  f'<p style="color:#8b95a3">{html.escape(d)}</p><div id="g">{imgs or "No images."}</div>')

    # ----------------------------------------------------- saved tests (runs/)
    RUN_FILES = ("run.json", "steps.csv", "log.txt")

    def run_dir(self, name):
        """Folder of a saved test (runs/<YYYYmmdd_HHMMSS>_<name>), None if the name is not one."""
        if not re.fullmatch(r"\d{8}_\d{6}_[A-Za-z0-9_.-]{0,80}", name or ""):
            return None
        d = os.path.join(self.runs_dir, name)
        return d if os.path.isdir(d) else None

    def day_log(self, name):
        """A file of runs/panel_log, None if the name is not one."""
        if not re.fullmatch(r"\d{4}-\d{2}-\d{2}[A-Za-z0-9_.-]{0,60}\.log", name or ""):
            return None
        p = os.path.join(self.runs_dir, "panel_log", name)
        return p if os.path.isfile(p) else None

    def run_info(self, d):
        try:
            with open(os.path.join(d, "run.json")) as f:
                return json.load(f)
        except (OSError, ValueError):
            return {}

    def runs(self):
        out = []
        try:
            names = [e.name for e in os.scandir(self.runs_dir) if e.is_dir() and self.run_dir(e.name)]
        except OSError:
            names = []
        for name in names:
            d = self.run_dir(name)
            try:
                key = os.stat(os.path.join(d, "run.json")).st_mtime
            except OSError:
                key = None
            if name not in self._run_cache or self._run_cache[name][0] != key:
                i = self.run_info(d)
                pol = (i.get("networks") or {}).get("policy", {}).get("label")
                smp = (i.get("networks") or {}).get("sampler", {}).get("label")
                res = i.get("result") or {}
                self._run_cache[name] = (key, {
                    "test": i.get("name", ""), "start": i.get("start", ""), "outcome": i.get("outcome"),
                    "seconds": i.get("seconds"), "steps": i.get("steps"), "subject": i.get("subject"),
                    "controller": i.get("controller"), "policy": pol, "sampler": smp.split(" (")[0] if smp else None,
                    "push": i.get("push_target_N"), "sim": i.get("simulated_robot"), "diameter": res.get("diameter")})
            out.append({"name": name, "active": bool(self.runlog and self.runlog.name == name), **self._run_cache[name][1]})
        try:
            days = sorted((e.name for e in os.scandir(os.path.join(self.runs_dir, "panel_log")) if self.day_log(e.name)),
                          reverse=True)
        except OSError:
            days = []
        return {"folder": self.runs_dir, "list": sorted(out, key=lambda r: r["name"], reverse=True), "days": days}

    def run_data(self, name):
        """run.json, the steps as columns (for the charts) and log.txt of a saved test."""
        d = self.run_dir(name)
        if not d:
            return None
        cols = ("t_run", "z", "fz", "target_z", "target_fz", "sent", "diameter_mm")
        data = {k: [] for k in cols}
        try:
            with open(os.path.join(d, "steps.csv"), newline="") as f:
                for r in csv.DictReader(f):
                    try:
                        vals = {k: float(r[k]) if r[k] not in ("", None) else None for k in cols}
                    except (ValueError, KeyError):
                        continue
                    for k, v in vals.items():
                        data[k].append(v if v is None or math.isfinite(v) else None)
        except OSError:
            pass
        try:
            with open(os.path.join(d, "log.txt"), errors="replace") as f:
                log = f.read()[-200000:]
        except OSError:
            log = ""
        return {"name": name, "path": d, "info": self.run_info(d), "steps": data, "log": log,
                "files": [f for f in self.RUN_FILES if os.path.isfile(os.path.join(d, f))],
                "active": bool(self.runlog and self.runlog.name == name)}

    # ------------------------------------------------------ ultrasound image
    def newest_recorded(self):
        """Newest complete img_N.png of the episode being recorded (the C++ numbers them without gaps)."""
        d = os.path.join(self.datasets_dir, self.dataset, "image")
        name, n = self._rec_last
        if name != self.dataset:
            n = -1
        while os.path.exists(os.path.join(d, f"img_{n + 1}.png")):
            n += 1
        self._rec_last = (self.dataset, n)
        for k in (n, n - 1):                                  # the last one may still be being written
            try:
                with open(os.path.join(d, f"img_{k}.png"), "rb") as f:
                    f.seek(-8, os.SEEK_END)
                    if f.read(4) == b"IEND":
                        return f.name
            except OSError:
                pass
        return None

    def raw_echo(self):
        """Path of the newest image without networks, or None."""
        if self.phase() == RECORDING:
            return self.newest_recorded()
        path = "/dev/shm/aurovas_echo_rec.jpg" if self.cpp_state == "REGISTER_EPISODE" else EchoPreview.OUT
        try:
            return path if time.time() - os.stat(path).st_mtime < 2 else None
        except OSError:
            return None

    def echo_source(self):
        if self.mock:
            return "mock"
        if self.cpp_state == "REGISTER_EPISODE":             # segmented only while recording: before, the live image of the C++
            try:
                fresh = time.time() - os.stat(os.path.join(self.ml_cfg.get("frames", "/dev/shm"), "aurovas_echo.jpg")).st_mtime < 2
            except OSError:
                fresh = False
            if self.ml_state == "watching" and self.phase() == RECORDING and fresh:
                return "ml"
        elif self.ml_state in ("loading", "ready", "watching"):
            return "ml"
        return "raw" if self.raw_echo() else "none"

    def echo_path(self, raw=False):
        src = self.echo_source()
        if src == "ml":
            return os.path.join(self.ml_cfg.get("frames", "/dev/shm"), "aurovas_echo_raw.jpg" if raw else "aurovas_echo.jpg")
        return self.raw_echo() if src == "raw" else None

    def echo_jpeg(self, raw=False):
        try:
            with open(self.echo_path(raw) or "", "rb") as f:
                return f.read()
        except OSError:
            return None

    def snapshot(self, since, fsince=0.0, path=""):
        self.preview.viewer = time.time()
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
            "run_name": self.run_name,
            "run_saving": self.runlog.name if self.runlog else None,
            "last_run": self.last_run,
            "runs_dir": self.runs_dir,
            "samples": self.samples,
            "fz_target": self.fz_target,
            "fz_max": self.fz_max,
            "loop_hz": self.loop_hz,
            "networks": {nid: {"label": n["label"], "choices": self.choices[nid]["list"], "only_for": n.get("only_for"),
                               "source": self.choices[nid]["source"], "selected": self.selected.get(nid)}
                         for nid, n in self.networks.items()},
            "run_time": (time.time() - self.t_run) if self.t_run and ph in (RUNNING, PAUSED, RECORDING) else None,
            "devices": [d.as_dict() for d in self.devices.values()],
            "robot": {"tip": self.tip if fresh else None, "box": self.box,
                      "box_status": self.box_status() if fresh else None},
            "manual": {"joints": self.joints if self.joints_fresh() else None, "points": self.points, "speed": self.speed,
                       "speeds": self.man_cfg.get("speeds", []), "steps": self.man_cfg.get("steps", [])},
            "force": self.force_view(ph, fsince),
            "echo": {"source": self.echo_source(),
                     "online": bool(self.devices.get("echo") and self.devices["echo"].state == "on")
                               or self.ml_state in ("loading", "ready", "watching")},
            "ml": {"connected": self.ml.connected, "state": self.ml_state, "info": self.ml_info,
                   "last": self.ml_last if ph in (RUNNING, PAUSED) else None,
                   "need": int(self.ml_cfg.get("params", {}).get("frames_to_success", 10))},
            "loop": {"hz": self.loop_rate() if ph in (RUNNING, PAUSED) else None},
            "result": self.result,
            "found": self.found,
            "path": self.path_view(path),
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
                    self._send(200, data, "image/png" if data[:4] == b"\x89PNG" else "image/jpeg")
            elif url.path == "/api/echo.stream":
                self._echo_stream("raw=1" in (url.query or ""))
            elif url.path == "/api/found.jpg":
                data = panel.found_jpg
                self._send(200 if data else 404, data or "no image", "image/jpeg" if data else "text/plain")
            elif url.path == "/api/recordings":
                self._send(200, json.dumps(panel.recordings()), "application/json")
            elif url.path == "/api/recording":
                r = panel.rec_data(parse_qs(url.query).get("name", [""])[0])
                self._send(200 if r else 404, json.dumps(r), "application/json")
            elif url.path.startswith("/recordings/"):
                self._recording_file(url.path[len("/recordings/"):])
            elif url.path == "/api/runs":
                self._send(200, json.dumps(panel.runs()), "application/json")
            elif url.path == "/api/run":
                r = panel.run_data(parse_qs(url.query).get("name", [""])[0])
                self._send(200 if r else 404, json.dumps(r), "application/json")
            elif url.path.startswith("/runs/"):
                self._run_file(url.path[len("/runs/"):], "dl=1" in (url.query or ""))
            elif url.path == "/api/state":
                q = parse_qs(url.query)
                since = int(q.get("since", ["0"])[0])
                fsince = float(q.get("fsince", ["0"])[0])
                self._send(200, json.dumps(panel.snapshot(since, fsince, q.get("path", [""])[0])), "application/json")
            else:
                self._send(404, "not found", "text/plain")

        def _echo_stream(self, raw):
            """Every new image as 4 bytes of length (big endian) + JPEG / PNG; length 0 = nothing new for 1 s.
            One connection for all: no round trip per image. On a slow link images are skipped, not queued."""
            self.connection.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 65536)
            self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.connection.settimeout(10)
            self.send_response(200)
            self.send_header("Content-Type", "application/octet-stream")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            last, t = None, time.time()
            try:
                while True:
                    path = panel.echo_path(raw)
                    try:
                        key = (path, os.stat(path).st_mtime_ns) if path else None
                        if key and key != last:
                            with open(path, "rb") as f:
                                data = f.read()
                            last, t = key, time.time()
                            self.wfile.write(struct.pack(">I", len(data)) + data)
                    except FileNotFoundError:
                        pass
                    if time.time() - t > 1:
                        t = time.time()
                        self.wfile.write(struct.pack(">I", 0))
                    time.sleep(0.015)
            except OSError:
                pass                                                       # page closed

        def _recording_file(self, rest):
            """/recordings/<name>/ (page), <name>.csv, <name>.zip, image/img_N.png: nothing else is served."""
            name, _, item = rest.partition("/")
            d = panel.rec_dir(name)
            if not d:
                return self._send(404, "not found", "text/plain")
            if item == "":
                return self._send(200, panel.rec_page(name), "text/html; charset=utf-8")
            if item == name + ".zip":
                self.send_response(200)
                self.send_header("Content-Type", "application/zip")
                self.send_header("Content-Disposition", f'attachment; filename="{name}.zip"')
                self.end_headers()
                try:
                    with zipfile.ZipFile(self.wfile, "w", zipfile.ZIP_STORED) as z:      # PNG: already compressed
                        if os.path.isfile(os.path.join(d, name + ".csv")):
                            z.write(os.path.join(d, name + ".csv"), f"{name}/{name}.csv")
                        for i in panel.rec_images(d):
                            z.write(os.path.join(d, "image", f"img_{i}.png"), f"{name}/image/img_{i}.png")
                except OSError:
                    pass                                                                  # download cancelled
                return
            if item != name + ".csv" and not re.fullmatch(r"image/img_\d+\.png", item):
                return self._send(404, "not found", "text/plain")
            try:
                with open(os.path.join(d, item), "rb") as f:
                    data = f.read()
            except OSError:
                return self._send(404, "not found", "text/plain")
            self._send(200, data, "image/png" if item.endswith(".png") else "text/csv; charset=utf-8")

        def _run_file(self, rest, download):
            """/runs/<test>/run.json | steps.csv | log.txt | <test>.zip and /runs/panel_log/<day>.log: nothing else.
            ?dl=1 asks the browser to save the file instead of showing it."""
            folder, _, item = rest.partition("/")
            if folder == "panel_log":
                path = panel.day_log(item)
            else:
                d = panel.run_dir(folder)
                if d and item == folder + ".zip":
                    self.send_response(200)
                    self.send_header("Content-Type", "application/zip")
                    self.send_header("Content-Disposition", f'attachment; filename="{folder}.zip"')
                    self.end_headers()
                    try:
                        with zipfile.ZipFile(self.wfile, "w", zipfile.ZIP_DEFLATED) as z:
                            for f in panel.RUN_FILES:
                                if os.path.isfile(os.path.join(d, f)):
                                    z.write(os.path.join(d, f), f"{folder}/{f}")
                    except OSError:
                        pass                                                              # download cancelled
                    return
                path = os.path.join(d, item) if d and item in panel.RUN_FILES else None
            try:
                with open(path, "rb") as f:
                    data = f.read()
            except (OSError, TypeError):
                return self._send(404, "not found", "text/plain")
            ctype = {"json": "application/json", "csv": "text/csv; charset=utf-8"}.get(path.rsplit(".", 1)[-1],
                                                                                       "text/plain; charset=utf-8")
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            if download:
                name = (folder + "_" + item) if folder != "panel_log" else item
                self.send_header("Content-Disposition", f'attachment; filename="{name}"')
            self.end_headers()
            self.wfile.write(data)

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
        panel.preview.stop()
        if panel.cpp_state not in (None, "START"):
            panel.link.send("QUIT")


if __name__ == "__main__":
    main()
