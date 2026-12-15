"""Record of the force-control runs and of the panel log, on disk.

  <runs>/<YYYYmmdd_HHMMSS>_<name>/   one folder per force-control run (from the first loop step to the C++ back in START)
      run.json     what was run (mode, subject, controller, networks, sampler, parameters, code version) and, at the
                   end, how it ended (outcome, duration, steps, aorta result)
      steps.csv    one row per loop step answered: robot pose and wrench (ROBOT line), the command sent (TARGET) and,
                   with the policy, what the ML server answered
      log.txt      the lines of the panel log during the run
  <runs>/panel_log/<YYYY-MM-DD>.log   the whole panel log, one file per day, never truncated

Files are written while the run goes (one line at a time, flushed): a crash leaves everything up to the last step.
No images (the recorded episodes have their own folder, datasets/).
"""

import csv
import json
import os
import re
import subprocess
import time

POSE = ["x", "y", "z", "r11", "r12", "r13", "r21", "r22", "r23", "r31", "r32", "r33", "fx", "fy", "fz"]
COLUMNS = (["time", "t_run"] + POSE
           + ["target_x", "target_y", "target_z", "target_fz", "sent"]
           + ["diameter_mm", "diameter_mean_mm", "ml_ms", "frames_ok", "done"])
NAME_RE = r"[A-Za-z0-9_.-]{0,60}"


def code_version(repo):
    """Commit of the repository and whether files differ from it (for run.json)."""
    try:
        commit = subprocess.run(["git", "-C", repo, "rev-parse", "--short", "HEAD"], capture_output=True, text=True,
                                timeout=5).stdout.strip()
        dirty = subprocess.run(["git", "-C", repo, "status", "--porcelain", "--untracked-files=no"],
                               capture_output=True, text=True, timeout=5).stdout.strip()
        return commit + (" + local changes" if dirty else "") if commit else "?"
    except (OSError, subprocess.SubprocessError):
        return "?"


def safe(text):
    return re.sub(r"[^A-Za-z0-9_.-]+", "_", text).strip("_")[:60]


class DailyLog:
    """The panel log, appended to <folder>/<date>.log."""

    def __init__(self, folder):
        self.folder = folder

    def write(self, t, level, text):
        try:
            os.makedirs(self.folder, exist_ok=True)
            with open(os.path.join(self.folder, time.strftime("%Y-%m-%d") + ".log"), "a") as f:
                f.write(f"{time.strftime('%H:%M:%S', time.localtime(t))} [{level}] {text}\n")
        except OSError:
            pass                                    # the log must never stop the panel


class RunLog:
    def __init__(self, runs_dir, name, info):
        self.t0 = time.time()
        self.name = os.path.basename(f"{time.strftime('%Y%m%d_%H%M%S', time.localtime(self.t0))}_{safe(name) or 'run'}")
        self.folder = os.path.join(runs_dir, self.name)
        os.makedirs(self.folder, exist_ok=False)
        self.info = dict(info, folder=self.folder, start=time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(self.t0)))
        self._write_json()
        self.steps = 0
        self._csv_file = open(os.path.join(self.folder, "steps.csv"), "w", newline="", buffering=1)
        self._csv = csv.writer(self._csv_file)
        self._csv.writerow(COLUMNS)
        self._log = open(os.path.join(self.folder, "log.txt"), "w", buffering=1)
        self.closed = False

    def _write_json(self):
        tmp = os.path.join(self.folder, "run.json.tmp")
        with open(tmp, "w") as f:
            json.dump(self.info, f, indent=1)
        os.replace(tmp, os.path.join(self.folder, "run.json"))

    def step(self, robot, target, sent, ml=None):
        """robot: the 15 values of the ROBOT line; target: (x, y, z, fz) of the TARGET; ml: the ML answer (dict) or None."""
        if self.closed:
            return
        now = time.time()
        ml = ml or {}
        row = ([f"{now:.3f}", f"{now - self.t0:.3f}"] + [f"{v:.6f}" for v in list(robot)[:15]]
               + [f"{v:.5f}" for v in target] + [int(bool(sent))]
               + [ml.get(k, "") for k in ("diameter", "diameter_mean", "ms", "frames_ok", "done")])
        self._csv.writerow(row)
        self.steps += 1

    def log(self, t, level, text):
        if not self.closed:
            self._log.write(f"{time.strftime('%H:%M:%S', time.localtime(t))} [{level}] {text}\n")

    def close(self, outcome):
        if self.closed:
            return
        self.closed = True
        end = time.time()
        self.info.update(end=time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(end)), seconds=round(end - self.t0, 2),
                         steps=self.steps, outcome=outcome)
        try:
            self._write_json()
        finally:
            self._csv_file.close()
            self._log.close()

    def set_result(self, result):
        """Results of the aorta found (the panel makes them after QUIT: the run may be closed already)."""
        self.info["result"] = {k: v for k, v in result.items() if k not in ("t", "d", "path", "id")}
        self._write_json()
