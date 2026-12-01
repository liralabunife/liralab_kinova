#!/usr/bin/env python3
"""Aurovas web panel: devices (Docker, Kinova, F/T, ...), the C++ state machine, force, robot.

Standard library only. Serves index.html and a small JSON API:
  GET  /api/state?since=<log id>   panel state + new log lines
  POST /api/action {"name": ..., ...}

The panel is the client of liralab_state_machine (TCP, see PROTOCOL.md). In force control with the
"Constant force" controller the panel itself answers the lock-step loop: TARGET x0;y0;z;fz at loop_hz,
x0/y0 = where the probe was when RUN was sent, fz = the target force set on the page.

  python3 panel/panel.py                         # simulation (a fake state machine), http://127.0.0.1:8095
  python3 panel/panel.py --real --host 0.0.0.0   # on the Jetson: runs the device commands of devices.json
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
import subprocess
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)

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
    return cmd.replace("{repo}", REPO) if cmd else cmd


# ============================================================================ devices
class Device:
    """One entry of devices.json. States: off, starting, on, stopping, error.

    start    command; long-running (kept as a process) unless "oneshot": true
    stop     optional command; otherwise the start process gets SIGINT, then SIGTERM
    check    optional command (exit 0 = on), "@cpp" = the panel is connected to the state machine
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

    def as_dict(self):
        return {"id": self.id, "name": self.name, "detail": self.detail, "state": self.state, "info": self.info,
                "can_start": bool(self.start_cmd) or bool(self.check_cmd), "busy": self.busy,
                "actions": [a["label"] for a in self.actions], "requires": self.requires}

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
            ok = self.check() if self.check_cmd and self.check_cmd != "@cpp" else False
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
            if self.loop:   # PID pulling the contact force towards the target
                self.fz += (self.target_fz - self.fz) * min(1.0, dt * 2.0)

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
                        self.target_fz, self.tare, self.loop = 0.0, 0.0, True
                        self._emit("INFO Force control ready: one ROBOT line is sent for every command")
                        self._emit(self._pose(True))
                threading.Thread(target=ready, daemon=True).start()
                return True
            if cmd == "TARGET":
                try:
                    self.target_fz = float(arg.split(";")[3])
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
    def __init__(self, cfg, mock):
        self.mock = mock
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
        self.datasets_dir = expand(cfg.get("datasets_dir", "{repo}/../datasets"))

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

        self.scan_networks()
        self.link = FakeStateMachine(self) if mock else CppLink(self, cpp.get("host", "127.0.0.1"), int(cpp.get("port", 5026)))
        threading.Thread(target=self._force_loop, daemon=True).start()
        self.log("Panel started" + (" in simulation" if mock else ""))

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
            paths = [] if self.mock else sorted(glob.glob(net.get("glob", "")))
            source = "disk"
            if not paths:
                paths, source = list(net.get("examples", [])), "examples"
            self.choices[nid] = {"list": [{"path": p, "label": self.checkpoint_label(p)} for p in paths], "source": source}
            if self.selected.get(nid) not in paths:
                self.selected.pop(nid, None)
                self.user_picked.discard(nid)
        self.apply_defaults()

    def apply_defaults(self):
        for nid, net in self.networks.items():
            if nid in self.user_picked:
                continue
            want = net.get("default_phantom") if self.phantom and net.get("default_phantom") else net.get("default")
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

    def missing_devices(self, app):
        return [self.devices[d].name for d in self.apps[app]["needs"]
                if d in self.devices and self.devices[d].state != "on"]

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
        if ph == HAND:
            return ("Probe in place? START records the episode" if self.cpp_state == "REGISTER_EPISODE"
                    else "Probe on the belly? START begins force control")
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
                    if self.cpp_state == "Z_FORCE_CONTROL":
                        if not self.loop_active:
                            self.loop_active = True
                            self.t_run = time.time()
                            self.log(f"Force loop running at {self.loop_hz:g} Hz, holding x={self.hold[0]:.3f} y={self.hold[1]:.3f}"
                                     if self.hold else "Force loop running")
                        self.awaiting_reply = True
                elif not self.loop_active:
                    self.hold = (v[0], v[1])      # latest pose before the loop: where the probe is held
            return
        if kind == "STATE":
            prev, self.cpp_state = self.cpp_state, rest
            if rest in ("START", "EXIT"):
                self.reset_run()
                if prev == "REGISTER_EPISODE":
                    self.dataset = self.new_dataset_name()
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

    def reset_run(self):
        self.run_sent = self.loop_active = self.recording = self.paused = False
        self.awaiting_reply = self.pending_tare = False
        self.t_run = None
        self.wrench = None

    def _force_loop(self):
        """Constant-force controller: answers every ROBOT line of the loop with one command, at loop_hz."""
        while True:
            time.sleep(0.003)
            if not (self.awaiting_reply and self.loop_active and not self.paused and self.cpp_state == "Z_FORCE_CONTROL"):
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
                off = [self.devices[r].name for r in dev.requires if r in self.devices and self.devices[r].state != "on"]
                if off:
                    return {"ok": False, "msg": f"{dev.name} needs {', '.join(off)} on first"}
                self.log(f"{dev.name}: start")
                (dev.mock_start if self.mock else dev.real_start)()
                return {"ok": True}
            if name == "device_stop":
                users = [d for d in self.devices.values() if dev.id in d.requires and d.state in ("on", "starting")]
                if users:
                    return {"ok": False, "msg": f"Stop first: {', '.join(d.name for d in users)}"}
                if dev.id == "kinova" and self.cpp_state not in (None, "START"):
                    self.send("QUIT")
                self.log(f"{dev.name}: stop")
                (dev.mock_stop if self.mock else dev.real_stop)()
                return {"ok": True}
            label = a.get("action")
            if self.mock:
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
            if locked and any(k in a for k in ("phantom", "controller", "network", "samples")):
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
                self.hold = None
                self.send("FORCE")
            return {"ok": True}

        if name == "start":
            ph = self.phase()
            if ph != HAND:
                return {"ok": False, "msg": "First HAND GUIDANCE"}
            if self.cpp_state == "REGISTER_EPISODE":
                self.send(f"RECORD {self.samples}")
                return {"ok": True}
            ctrl = self.apps[self.app]["controllers"][self.controller]
            if ctrl.get("client") != "panel":
                return {"ok": False, "msg": f"{ctrl['label']} needs the ML client, not connected yet: use Constant force"}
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
        if self.mock:
            for d in self.devices.values():
                d.mock_tick()

    def slow_tick(self):
        if not self.mock:
            for d in self.devices.values():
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

    def snapshot(self, since):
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
            "apps": {k: {"label": v["label"], "needs": v["needs"],
                         "controllers": {c: {"label": cv["label"], "networks": cv.get("networks", []),
                                             "ready": cv.get("client") == "panel"}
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
            "force": {"wrench": self.wrench if ph in (RUNNING, PAUSED) else None},
            "echo": {"source": "mock" if self.mock else "none",
                     "online": bool(self.devices.get("echo") and self.devices["echo"].state == "on")},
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
            elif url.path == "/api/state":
                since = int(parse_qs(url.query).get("since", ["0"])[0])
                self._send(200, json.dumps(panel.snapshot(since)), "application/json")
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
    ap.add_argument("--config", default=os.path.join(HERE, "devices.json"))
    args = ap.parse_args()

    with open(args.config) as f:
        cfg = json.load(f)
    panel = Panel(cfg, mock=not args.real)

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
    print(f"Aurovas panel on http://{args.host}:{args.port} ({'real' if args.real else 'simulation'})", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if panel.cpp_state not in (None, "START"):
            panel.link.send("QUIT")


if __name__ == "__main__":
    main()
