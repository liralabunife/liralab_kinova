#!/usr/bin/env python3
"""Aurovas ML client: ultrasound -> segmentation -> ACT or diffusion policy -> force-control target.

Runs in the aurovas-ml container (GPU). It does NOT talk to the C++: the web panel stays the only client of
liralab_state_machine and, in force control with the "Policy (IL)" controller, asks this server one action per
loop step. Same computation as ACT/liralab/liralab_GUI.py (__run_aorta_force_control_app):

  frame -> 640x360 -> ROI 256x256 -> Segmentator (HarD-MSEG) -> mask, diameter (enclosing circle)
  image  = [R: ultrasound, G: mask, B: mask] / 255             state = [x, y, z (from the initial pose), fx, fy, fz]
  action = policy.select_action -> x, y, z (initial-pose frame), fz -> clip +-force_limit, low-pass
           (lerobot ACT or Diffusion Policy; diffusion: chosen sampler, U-Net as matmul in a CUDA graph, see FastUNet)
  target = T_initial_0 * action                                 done = diameter > min_diameter in frames_to_success frames

Differences from the GUI, same results: the HarD-MSEG forward runs in a CUDA graph (checked against the normal
forward when loaded), the enclosing circle is computed on the outer contour (same circle, much faster on large masks).

Protocol: TCP, one text line per message (port 5027).
  PING                         -> PONG
  LOAD {json}                  -> OK <text> | ERROR <text>     networks + image source (see Server.load)
  BEGIN v0;...;v11             -> OK | ERROR                    initial pose (ROBOT line of the C++)
  STEP v0;...;v14              -> ACTION x;y;z;fz;diameter_mm;step_ms;frames_ok;done | ERROR
  END                          -> OK                            end of the run (preview again)
  UNLOAD                       -> OK                            release the image source (the C++ recorder needs it)
  WATCH {json}                 -> OK <text> | ERROR <text>     episode recording: segment the newest image the C++
                                                                writes in {"folder"} (as liralab_realtime_folder_inference.py),
                                                                display only, nothing is saved; {"seg", "seg_model"} as LOAD

The latest image (with mask and circle) is written as JPEG to <frames>/aurovas_echo.jpg (and _raw.jpg), shown by the panel.

  python3 ml/ml_server.py --act-repo /aurovas/ACT --root /aurovas
"""

import argparse
import json
import math
import os
import socket
import sys
import tempfile
import threading
import time
import traceback

import cv2
import numpy as np
import torch

DEFAULTS = {
    "roi": [199, 59, 256, 256],      # x, y, w, h in the 640x360 frame (liralab_GUI.py)
    "pixel_to_mm": 1.0 / 1.8,        # 1.8 pixels = 1 mm in this ROI (zoom 27 Hz)
    "min_diameter": 9.0,             # mm
    "frames_to_success": 10,
    "force_limit": 12.0,             # N
    "lowpass_hz": 0.5,
    "task": "Guide the ultrasound on the abdomen to find and center the aorta.",
}


def log(*a):
    print(time.strftime("%H:%M:%S"), *a, flush=True)


# ============================================================================ image source
class Source:
    """Latest frame of a capture device (/dev/videoN) or of a video file played in real time, looping."""

    def __init__(self, spec):
        self.spec = spec
        self.is_file = not (spec.isdigit() or spec.startswith("/dev/"))
        dev = int(spec) if spec.isdigit() else spec
        self.cap = cv2.VideoCapture(dev) if self.is_file else cv2.VideoCapture(dev, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise RuntimeError(f"cannot open image source {spec}")
        if not self.is_file:
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        fps = self.cap.get(cv2.CAP_PROP_FPS)
        self.period = 1.0 / fps if self.is_file and 1 < fps < 200 else 0.0
        self.frame, self.seq, self.t = None, 0, 0.0
        self.cond = threading.Condition()
        self.running = True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()
        t0 = time.time()
        with self.cond:                                    # first non-black frame (as the GUI)
            while self.running and (self.frame is None or self.frame.max() == 0) and time.time() - t0 < 10:
                self.cond.wait(0.5)
        if self.frame is None:
            self.close()
            raise RuntimeError(f"no image from {spec}")

    def _run(self):
        nxt = time.time()
        while self.running:
            ok, f = self.cap.read()
            if not ok:
                if self.is_file:
                    self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                    continue
                time.sleep(0.05)
                continue
            if self.period:                                # play the file at its own speed
                nxt += self.period
                d = nxt - time.time()
                if d > 0:
                    time.sleep(d)
                else:
                    nxt = time.time()
            with self.cond:
                self.frame, self.seq, self.t = f, self.seq + 1, time.time()
                self.cond.notify_all()

    def latest(self):
        with self.cond:
            return self.frame, self.seq

    def close(self):
        self.running = False
        self.thread.join(timeout=2)
        self.cap.release()


# ============================================================================ networks
def diameter_mm(mask_u8, pixel_to_mm):
    """GUI rule: one connected area -> 2 * int(radius of the minimum enclosing circle) * pixel_to_mm, else 0.
    The circle of a single area is the circle of its outer contour (same convex hull)."""
    cs, _ = cv2.findContours(mask_u8, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if len(cs) != 1:
        return 0.0, None
    (cx, cy), r = cv2.minEnclosingCircle(cs[0])
    return 2.0 * int(r) * pixel_to_mm, (int(cx), int(cy), int(r))


class Seg:
    """liralab Segmentator (HarD-MSEG / SeResNet50 / UnetPP) with the forward in a CUDA graph when possible."""

    def __init__(self, weights, kind, device, tmpdir, use_graph=True):
        from liralab.utils.segmentator import Segmentator
        self.random = weights == "random"
        if self.random:                                   # timing tests only
            weights = os.path.join(tmpdir, f"random_{kind}.pth")
            torch.save(self._random_net(kind).state_dict(), weights)
        self.s = Segmentator(weights, kind)
        self.s.model.to(device).eval()
        self.s.device = device
        self.kind, self.device = kind, device
        self.graph = None
        if use_graph and device.type == "cuda" and kind == "HarDMSEG":
            try:
                self._capture()
            except Exception as e:
                self.graph = None
                log(f"segmentation: CUDA graph not possible ({type(e).__name__}: {str(e)[:100]}), normal forward")

    @staticmethod
    def _random_net(kind):
        if kind == "HarDMSEG":
            from segmentation_models.hardsmeg.HarDNet_MSEG.lib.HarDMSEG import HarDMSEG
            return HarDMSEG()
        from monai.networks.nets import FlexibleUNet
        net = FlexibleUNet(in_channels=3, out_channels=2, backbone="efficientnet-b2", pretrained=False,
                           is_pad=False, pre_conv=None)
        net.segmentation_head = torch.nn.Conv2d(16, 3, kernel_size=1)
        return net

    def _capture(self):
        model = self.s.model
        self.x = torch.zeros(1, 3, 256, 256, device=self.device)

        def fwd():
            out = model(self.x)
            return out[0] if isinstance(out, tuple) else out
        side = torch.cuda.Stream()
        side.wait_stream(torch.cuda.current_stream())
        with torch.cuda.stream(side), torch.no_grad():
            for _ in range(3):
                fwd()
        torch.cuda.current_stream().wait_stream(side)
        g = torch.cuda.CUDAGraph()
        with torch.no_grad(), torch.cuda.graph(g):
            self.y = fwd()
        self.graph = g

    def mask(self, roi_bgr):
        """[256, 256] float32 class indices, as Segmentator.get_segmented_mask."""
        if self.graph is None:
            return self.s.get_segmented_mask(roi_bgr)
        x = self.s.transform(image=roi_bgr)["image"].unsqueeze(0)
        with torch.no_grad():
            self.x.copy_(x)
            self.graph.replay()
            m = (torch.sigmoid(self.y) > 0.5).float().squeeze().cpu().numpy()
        if m.shape != (256, 256):
            m = cv2.resize(m, (256, 256), interpolation=cv2.INTER_NEAREST)
        return m.astype(np.float32, copy=False)

    def check_graph(self, roi_bgr):
        """Mask of the CUDA graph vs the normal forward on one frame: fraction of equal pixels."""
        if self.graph is None:
            return None
        a = self.mask(roi_bgr)
        b = self.s.get_segmented_mask(roi_bgr)
        return float((a == b).mean())


POLICY_TYPES = ("act", "diffusion")


class FastUNet(torch.nn.Module):
    """The U-Net of a lerobot diffusion policy, faster on the Jetson, same numbers.

    Two changes, nothing else: every Conv1d is computed as one matrix product (im2col): on sequences of 16 steps cuDNN
    picks a slow kernel, the product is the same sum in another order; and the whole U-Net forward runs in a CUDA graph
    (batch 1), replayed for every denoising step. Checked against the original U-Net when built (check())."""

    def __init__(self, unet, horizon, action_dim, cond_dim, device):
        super().__init__()
        self.unet = unet
        self.convs = [c for c in unet.modules() if isinstance(c, torch.nn.Conv1d)]
        self.x = torch.zeros(1, horizon, action_dim, device=device)
        self.t = torch.zeros(1, dtype=torch.long, device=device)
        self.c = torch.zeros(1, cond_dim, device=device)
        self.graph = None

    @staticmethod
    def _matmul_conv(conv):
        (k,), (p,), (s,) = conv.kernel_size, conv.padding, conv.stride
        if conv.dilation != (1,) or conv.groups != 1 or conv.padding_mode != "zeros":
            raise ValueError(f"Conv1d not supported: {conv}")
        w = conv.weight.detach().reshape(conv.out_channels, -1).t().contiguous()       # (in * k, out)
        b = None if conv.bias is None else conv.bias.detach()

        def forward(x):
            cols = torch.nn.functional.pad(x, (p, p)).unfold(2, k, s)                 # (B, in, L, k)
            n, ci, length, _ = cols.shape
            cols = cols.permute(0, 2, 1, 3).reshape(n * length, ci * k)
            y = cols @ w if b is None else torch.addmm(b, cols, w)
            return y.reshape(n, length, -1).transpose(1, 2)
        return forward

    def build(self):
        for c in self.convs:
            c.forward = self._matmul_conv(c)                  # instance attribute: the class forward stays for restore()
        side = torch.cuda.Stream()
        side.wait_stream(torch.cuda.current_stream())
        with torch.cuda.stream(side), torch.no_grad():
            for _ in range(3):
                self.unet(self.x, self.t, global_cond=self.c)
        torch.cuda.current_stream().wait_stream(side)
        g = torch.cuda.CUDAGraph()
        with torch.no_grad(), torch.cuda.graph(g):
            self.y = self.unet(self.x, self.t, global_cond=self.c)
        self.graph = g

    def restore(self):
        for c in self.convs:
            c.__dict__.pop("forward", None)
        self.graph = None

    def check(self, timesteps):
        """Largest difference from the original U-Net (cuDNN, no graph) on random inputs, relative to its output."""
        worst = 0.0
        with torch.no_grad():
            for t in timesteps:
                x, c = torch.randn_like(self.x), torch.randn_like(self.c)
                tt = torch.full_like(self.t, int(t))
                saved = [c_.__dict__.pop("forward", None) for c_ in self.convs]
                ref = self.unet(x, tt, global_cond=c)
                for c_, f in zip(self.convs, saved):
                    if f is not None:
                        c_.forward = f
                out = self(x, tt, global_cond=c)
                worst = max(worst, float((out - ref).abs().max() / ref.abs().max().clamp_min(1e-6)))
        return worst

    def forward(self, x, timestep, global_cond=None):
        if self.graph is None or x.shape != self.x.shape:
            return self.unet(x, timestep, global_cond=global_cond)
        self.x.copy_(x)
        self.t.copy_(timestep.reshape(self.t.shape) if torch.is_tensor(timestep) else torch.full_like(self.t, int(timestep)))
        self.c.copy_(global_cond)
        self.graph.replay()
        return self.y.clone()


class Policy:
    """lerobot policy of the force control: act or diffusion (state 6, action 4, one ultrasound image).

    select_action as in lerobot (and liralab_lerobot_control.py): a chunk is computed when the queue of actions is empty,
    then one action per step. Diffusion: the sampler can be changed (set_sampler): "DDPM-100" = as trained."""

    def __init__(self, path, device, tmpdir):
        self.random = path == "random"
        self.device = device
        if self.random:                                   # timing tests only: same architecture, no normalization
            from lerobot.configs.types import FeatureType, PolicyFeature
            from lerobot.policies.act.configuration_act import ACTConfig
            from lerobot.policies.act.modeling_act import ACTPolicy
            cfg = ACTConfig(
                input_features={"observation.images.top": PolicyFeature(FeatureType.VISUAL, (3, 256, 256)),
                                "observation.state": PolicyFeature(FeatureType.STATE, (6,))},
                output_features={"action": PolicyFeature(FeatureType.ACTION, (4,))},
                pretrained_backbone_weights=None, chunk_size=100, n_action_steps=1, device=device.type)
            self.policy = ACTPolicy(cfg)
            self.pre = self.post = None
        else:
            from lerobot.policies.factory import get_policy_class, make_pre_post_processors
            path, kind = self._compatible(path, tmpdir)
            self.policy = get_policy_class(kind).from_pretrained(path)
            self.pre, self.post = make_pre_post_processors(
                self.policy.config, path, preprocessor_overrides={"device_processor": {"device": str(device)}})
        self.policy.to(device).eval()
        self.kind = self.policy.name
        c = self.policy.config
        self.state_dim = c.input_features["observation.state"].shape[0]
        self.action_dim = c.output_features["action"].shape[0]
        self.fast, self.fast_note = None, ""
        if self.kind == "diffusion":
            self.trained_sampler = f"{c.noise_scheduler_type}-{c.num_inference_steps or c.num_train_timesteps}"
            self.sampler = None
            self.set_sampler(None)
            self._fast_unet()
        self.policy.reset()

    @property
    def desc(self):
        c = self.policy.config
        if self.kind == "diffusion":
            return (f"diffusion, sampler {self.sampler}{' (as trained)' if self.sampler == self.trained_sampler else ''}, "
                    f"n_obs_steps {c.n_obs_steps}, horizon {c.horizon}, n_action_steps {c.n_action_steps}, "
                    f"U-Net {self.fast_note}, state {self.state_dim}, action {self.action_dim}")
        return f"{self.kind}, chunk {c.chunk_size}, n_action_steps {c.n_action_steps}, state {self.state_dim}, action {self.action_dim}"

    def set_sampler(self, spec):
        """Diffusion only. spec "DDPM-100" / "DDIM-10" ...; None or "" = the one of the training config.
        DDIM on a network trained with DDPM: same noise schedule (betas) and the same trained network, fewer denoising
        steps (as the Diffusion Policy paper does on the real robot). Same parameters as lerobot's DiffusionModel."""
        if self.kind != "diffusion":
            return
        spec = (spec or self.trained_sampler).upper()
        if spec == self.sampler:
            return
        name, _, steps = spec.partition("-")
        c = self.policy.config
        if name not in ("DDPM", "DDIM") or not steps.isdigit() or not 1 <= int(steps) <= c.num_train_timesteps:
            raise ValueError(f"sampler {spec}: DDPM-n or DDIM-n with 1 <= n <= {c.num_train_timesteps}")
        from lerobot.policies.diffusion.modeling_diffusion import _make_noise_scheduler
        m = self.policy.diffusion
        m.noise_scheduler = _make_noise_scheduler(
            name, num_train_timesteps=c.num_train_timesteps, beta_start=c.beta_start, beta_end=c.beta_end,
            beta_schedule=c.beta_schedule, clip_sample=c.clip_sample, clip_sample_range=c.clip_sample_range,
            prediction_type=c.prediction_type)
        m.num_inference_steps = int(steps)
        self.sampler = spec

    def _fast_unet(self):
        if self.device.type != "cuda":
            self.fast_note = "normal (CPU)"
            return
        c, m = self.policy.config, self.policy.diffusion
        obs = {"observation.state": torch.zeros(1, c.n_obs_steps, self.state_dim, device=self.device)}
        if c.image_features:                              # global_cond_dim of DiffusionModel, from a dummy observation
            shape = next(iter(c.image_features.values())).shape
            obs["observation.images"] = torch.zeros(1, c.n_obs_steps, len(c.image_features), *shape, device=self.device)
        with torch.no_grad():
            cond_dim = m._prepare_global_conditioning(obs).shape[-1]
        fast = FastUNet(m.unet, c.horizon, self.action_dim, cond_dim, self.device)
        try:
            fast.build()
            err = fast.check([0, c.num_train_timesteps // 2, c.num_train_timesteps - 1])
        except Exception as e:
            fast.restore()
            self.fast_note = "normal"
            log(f"policy: fast U-Net not possible ({type(e).__name__}: {str(e)[:120]}), normal forward")
            return
        if err > 1e-3:
            fast.restore()
            self.fast_note = "normal"
            log(f"policy: fast U-Net differs from the original by {err:.1e}, normal forward")
            return
        m.unet = fast
        self.fast = fast
        self.fast_note = f"matmul + CUDA graph (= original within {err:.0e})"

    @staticmethod
    def _compatible(path, tmpdir):
        """Checkpoint of a newer lerobot: the same files (links) with a config.json without the fields this version does
        not know. Only empty fields are dropped; one with a value could change the network, so it is an error.
        Returns (folder to load, policy type)."""
        import dataclasses
        from lerobot.policies.factory import get_policy_class
        with open(os.path.join(path, "config.json")) as f:
            cfg = json.load(f)
        kind = cfg.get("type")
        if kind not in POLICY_TYPES:
            raise ValueError(f"policy type {kind}: supported {', '.join(POLICY_TYPES)}")
        unknown = set(cfg) - {f.name for f in dataclasses.fields(get_policy_class(kind).config_class)} - {"type"}
        used = [k for k in unknown if cfg[k] not in (None, False, [], {}, "")]
        if used:
            raise ValueError(f"policy saved by a newer lerobot, unknown settings: {used}")
        cfg["pretrained_backbone_weights"] = None            # they are in the checkpoint: no download from the internet
        d = tempfile.mkdtemp(prefix="policy_", dir=tmpdir)
        for name in os.listdir(path):
            if name != "config.json":
                os.symlink(os.path.join(os.path.abspath(path), name), os.path.join(d, name))
        with open(os.path.join(d, "config.json"), "w") as f:
            json.dump({k: v for k, v in cfg.items() if k not in unknown}, f, indent=2)
        if unknown:
            log(f"policy config: ignored empty fields of a newer lerobot: {sorted(unknown)}")
        return d, kind

    def reset(self):
        self.policy.reset()

    def act(self, image, state, task):
        obs = {"observation.images.top": image, "observation.state": state, "task": task}
        with torch.no_grad():
            if self.pre is None:
                a = self.policy.select_action({k: v.to(self.device) for k, v in obs.items() if k != "task"})
            else:
                a = self.post(self.policy.select_action(self.pre(obs)))
        return a[0].detach().float().cpu().numpy()


# ============================================================================ server
def pose_matrix(v):
    """ROBOT x;y;z;r11..r33 -> 4x4 (get_tran_from_state of the GUI)."""
    return np.array([[v[3], v[4], v[5], v[0]], [v[6], v[7], v[8], v[1]], [v[9], v[10], v[11], v[2]], [0, 0, 0, 1]],
                    dtype=np.float64)


class Server:
    def __init__(self, args):
        self.args = args
        self.device = torch.device(args.device)
        self.tmp = os.path.join("/tmp", "aurovas_ml")
        os.makedirs(self.tmp, exist_ok=True)
        self.gpu = threading.Lock()              # one inference at a time (preview / step)
        self.seg_cache, self.policy_cache = {}, {}
        self.seg = self.policy = self.source = None
        self.p = dict(DEFAULTS)
        self.running = False                     # BEGIN .. END
        self.view = None                         # (image_bgr, mask 256x256, circle, diameter) for the JPEG writer
        self.watch_dir, self.watch_shown = None, None
        self.view_seq = 0
        self.view_cond = threading.Condition()
        self.out = os.path.join(args.frames, "aurovas_echo.jpg")
        threading.Thread(target=self._preview, daemon=True).start()
        threading.Thread(target=self._writer, daemon=True).start()

    # ---------------------------------------------------------------- paths
    def path(self, p):
        """Host path (as the panel sees it) -> path in this container."""
        if p and p != "random" and self.args.root and self.args.host_root and p.startswith(self.args.host_root.rstrip("/") + "/"):
            return self.args.root.rstrip("/") + p[len(self.args.host_root.rstrip("/")):]
        return p

    # ---------------------------------------------------------------- commands
    def load(self, cfg):
        """cfg: {"seg": path|"random", "seg_model": "HarDMSEG", "policy": path|"random"|null, "source": "/dev/video0"|file,
                 "sampler": "DDIM-10"|"DDPM-100"|"" (diffusion policies; empty = as trained),
                 "host_root": "/home/x/Code/Aurovas", + optional DEFAULTS keys}"""
        if cfg.get("host_root"):
            self.args.host_root = cfg["host_root"]
        self.end()
        self.p = dict(DEFAULTS)
        self.p.update({k: cfg[k] for k in DEFAULTS if k in cfg})
        msgs = []
        t0 = time.time()

        self.watch_dir = None
        msgs.append(self.load_seg(cfg))

        pol = self.path(cfg.get("policy") or "")
        self.policy = None
        if pol:
            if pol != "random" and not os.path.isfile(os.path.join(pol, "config.json")):
                raise FileNotFoundError(f"policy checkpoint not found (no config.json): {pol}")
            with self.gpu:
                if pol not in self.policy_cache:
                    self.policy_cache.clear()
                    self.policy_cache[pol] = Policy(pol, self.device, self.tmp)
                self.policy = self.policy_cache[pol]
                self.policy.set_sampler(cfg.get("sampler"))       # diffusion only; empty = as trained
            if self.policy.state_dim != 6 or self.policy.action_dim != 4:
                raise ValueError(f"policy has state {self.policy.state_dim} / action {self.policy.action_dim}, "
                                 "force control needs state 6 (x y z fx fy fz) and action 4 (x y z fz)")
            parts = pol.rstrip("/").split("/")                 # .../<name>/checkpoints/<step>/pretrained_model
            name = f"{parts[-4]} {parts[-2]}" if len(parts) >= 4 and parts[-3] == "checkpoints" else parts[-1]
            msgs.append(f"policy {'random' if pol == 'random' else name} ({self.policy.desc})")

        src = self.path(cfg.get("source") or "")
        if not src:
            raise ValueError("no image source")
        if self.source is None or self.source.spec != src:
            if self.source:
                self.source.close()
                self.source = None
            self.source = Source(src)
        msgs.append(f"image {src}")

        # warm-up on real frames (cuDNN autotune, lerobot lazy init) and CUDA-graph check
        frame, _ = self.source.latest()
        roi = self.roi(frame)
        with self.gpu:
            same = self.seg.check_graph(roi)
            for _ in range(3):
                self.seg.mask(roi)
            if self.policy:
                img = torch.zeros(1, 3, 256, 256)
                st = torch.zeros(1, 6)
                for _ in range(3):
                    self.policy.act(img, st, self.p["task"])
                self.policy.reset()
        if same is not None:
            msgs.append(f"graph mask = normal mask on {same * 100:.2f}% of the pixels")
            if same < 0.995:
                log("segmentation: CUDA graph differs from the normal forward, using the normal forward")
                self.seg.graph = None
        if self.seg.random or (self.policy and self.policy.random):
            msgs.append("RANDOM WEIGHTS: timing test only")
        msgs.append(f"{time.time() - t0:.1f} s")
        return "; ".join(msgs)

    def load_seg(self, cfg):
        seg_path, kind = self.path(cfg.get("seg") or ""), cfg.get("seg_model", "HarDMSEG")
        if not seg_path:
            raise ValueError("no segmentation checkpoint")
        if seg_path != "random" and not os.path.isfile(seg_path):
            raise FileNotFoundError(f"segmentation checkpoint not found: {seg_path}")
        key = (seg_path, kind)
        with self.gpu:
            if key not in self.seg_cache:
                self.seg_cache.clear()           # one at a time: the GPU memory is shared with the CPU
                torch.cuda.empty_cache() if self.device.type == "cuda" else None
                self.seg_cache[key] = Seg(seg_path, kind, self.device, self.tmp, not self.args.no_graph)
            self.seg = self.seg_cache[key]
        return f"segmentation {os.path.basename(seg_path)} ({kind}{', CUDA graph' if self.seg.graph else ''})"

    def watch(self, cfg):
        """Episode recording: the C++ owns the capture card and writes <folder>/img_N.png at 10 Hz."""
        if cfg.get("host_root"):
            self.args.host_root = cfg["host_root"]
        self.unload()
        msg = self.load_seg(cfg)
        folder = self.path(cfg.get("folder") or "")
        if not folder:
            raise ValueError("no folder")
        self.watch_dir, self.watch_shown = folder, None
        return f"{msg}; showing the newest image of {folder}"

    def newest_png(self):
        """Second newest img_N.png (the newest may still be being written), by index N."""
        try:
            idx = [int(e.name[4:-4]) for e in os.scandir(self.watch_dir)
                   if e.name.startswith("img_") and e.name.endswith(".png") and e.name[4:-4].isdigit()]
        except OSError:
            return None
        if len(idx) < 2:
            return None
        return os.path.join(self.watch_dir, f"img_{sorted(idx)[-2]}.png")

    def unload(self):
        self.end()
        self.watch_dir = None
        if self.source:
            self.source.close()
            self.source = None

    def begin(self, v):
        if not self.policy or not self.source:
            raise RuntimeError("LOAD a policy and an image source first")
        if len(v) < 12:
            raise ValueError("BEGIN needs the 12 pose values")
        self.T_initial_0 = pose_matrix(v)
        self.T_0_initial = np.linalg.inv(self.T_initial_0)
        self.policy.reset()
        self.fz_filt, self.t_filt = 0.0, time.perf_counter()     # LowPassFilter(0.5), initial value 0 (GUI)
        self.frames_ok, self.diam_sum = 0, 0.0
        self.running = True
        return "OK"

    def end(self):
        self.running = False

    def roi(self, frame):
        x, y, w, h = self.p["roi"]
        f = cv2.resize(frame, (640, 360))
        f = f[max(0, y):y + h, max(0, x):x + w]
        if f.shape[0] != f.shape[1]:
            raise ValueError(f"ROI must be square: {f.shape[:2]}")
        return f

    def segment(self, frame):
        roi = self.roi(frame)
        mask255 = (self.seg.mask(roi) * 255.0).astype(np.uint8)
        roi = cv2.resize(roi, (256, 256))
        d, circle = diameter_mm(mask255, self.p["pixel_to_mm"])
        self.publish(roi, mask255, circle, d)
        return roi, mask255, d

    def step(self, v):
        if not self.running:
            raise RuntimeError("BEGIN first")
        if len(v) < 15:
            raise ValueError("STEP needs pose and force (15 values)")
        t0 = time.perf_counter()
        T_curr_initial = self.T_0_initial @ pose_matrix(v)
        state = np.concatenate([T_curr_initial[:3, 3], v[12:15]]).astype(np.float32)
        frame, _ = self.source.latest()
        with self.gpu:
            roi, mask255, d = self.segment(frame)
            img = np.stack([roi[:, :, 0], mask255, mask255], axis=2)
            img = torch.from_numpy(img).permute(2, 0, 1).unsqueeze(0).float().div_(255.0)
            a = self.policy.act(img, torch.from_numpy(state).unsqueeze(0), self.p["task"])

        # success condition of the GUI
        done = False
        if d > self.p["min_diameter"]:
            self.frames_ok += 1
            self.diam_sum += d
            done = self.frames_ok >= self.p["frames_to_success"]

        # force: clip, then the GUI low-pass filter (first order, dt = time since the last step)
        lim = self.p["force_limit"]
        fz = float(np.clip(a[3], -lim, lim))
        now = time.perf_counter()
        dt, self.t_filt = now - self.t_filt, now
        rc = 1.0 / (2.0 * math.pi * self.p["lowpass_hz"])
        self.fz_filt += dt / (rc + dt) * (fz - self.fz_filt)

        T = np.eye(4)
        T[:3, 3] = a[0:3]
        target = self.T_initial_0 @ T
        ms = (time.perf_counter() - t0) * 1000.0
        mean_d = self.diam_sum / self.frames_ok if self.frames_ok else 0.0
        vals = [target[0, 3], target[1, 3], target[2, 3], self.fz_filt]
        return ("ACTION " + ";".join(f"{x:.4f}" for x in vals) +
                f";{(mean_d if done else d):.2f};{ms:.1f};{self.frames_ok};{int(done)};{d:.2f}")   # last: diameter of this frame

    # ---------------------------------------------------------------- preview + JPEG
    def _preview(self):
        """While loaded and not running: segment the latest frame a few times per second (probe positioning)."""
        last = -1
        while True:
            time.sleep(0.1 if self.watch_dir else 0.15)
            if self.watch_dir and self.seg:
                try:
                    name = self.newest_png()
                    if name and name != self.watch_shown:
                        img = cv2.imread(name)
                        if img is not None:
                            self.watch_shown = name
                            with self.gpu:
                                mask255 = (self.seg.mask(img) * 255.0).astype(np.uint8)
                            # whole C++ ROI, as the folder script: the diameter calibration does not apply here
                            _, circle = diameter_mm(mask255, 1.0)
                            self.publish(img, mask255, circle, None, os.path.basename(name))
                except Exception as e:
                    log("watch:", e)
                    time.sleep(1)
                continue
            if self.running or not self.source or not self.seg:
                continue
            try:
                frame, seq = self.source.latest()
                if seq == last or frame is None:
                    continue
                last = seq
                with self.gpu:
                    if not self.running:
                        self.segment(frame)
            except Exception as e:
                log("preview:", e)
                time.sleep(1)

    def publish(self, img, mask255, circle, d, label=None):
        with self.view_cond:
            self.view = (img, mask255, circle, d, self.running, label)
            self.view_seq += 1
            self.view_cond.notify()

    def _writer(self):
        """JPEG of the latest segmented image, outside the control loop."""
        seq = 0
        while True:
            with self.view_cond:
                while self.view_seq == seq:
                    self.view_cond.wait()
                seq, (img, mask, circle, d, running, label) = self.view_seq, self.view
            try:
                h, w = img.shape[:2]
                k = 512.0 / max(h, w) if h == w else 768.0 / max(h, w)
                W, H = int(round(w * k)), int(round(h * k))
                raw = cv2.resize(img, (W, H), interpolation=cv2.INTER_LINEAR)
                vis = raw.copy()
                m = cv2.resize(mask, (W, H), interpolation=cv2.INTER_NEAREST) > 0
                green = np.zeros_like(vis)
                green[:, :, 1] = 255
                vis[m] = cv2.addWeighted(vis, 0.6, green, 0.4, 0)[m]
                sx, sy = W / mask.shape[1], H / mask.shape[0]
                if circle:
                    cx, cy = int(circle[0] * sx), int(circle[1] * sy)
                    cv2.circle(vis, (cx, cy), int(circle[2] * (sx + sy) / 2), (34, 153, 210), 2)
                    cv2.drawMarker(vis, (cx, cy), (34, 153, 210), cv2.MARKER_CROSS, 16, 2)
                if d is None:
                    ok, txt = False, f"recording {label}" if label else ""
                else:
                    ok = d > self.p["min_diameter"]
                    txt = f"diameter {d:.1f} mm" if d > 0 else "no single area"
                cv2.putText(vis, txt, (12, H - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (80, 185, 63) if ok else (200, 200, 200), 2)
                for img, name in ((vis, self.out), (raw, self.out.replace(".jpg", "_raw.jpg"))):
                    ok_, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])
                    tmp = name + ".tmp"
                    with open(tmp, "wb") as f:
                        f.write(buf.tobytes())
                    os.replace(tmp, name)
                info = {"t": time.time(), "diameter": d, "running": running}
                with open(self.out + ".json.tmp", "w") as f:
                    json.dump(info, f)
                os.replace(self.out + ".json.tmp", self.out.replace(".jpg", ".json"))
            except Exception as e:
                log("jpeg:", e)

    # ---------------------------------------------------------------- TCP
    def handle(self, line):
        cmd, _, arg = line.partition(" ")
        try:
            if cmd == "PING":
                return "PONG"
            if cmd == "LOAD":
                return "OK " + self.load(json.loads(arg))
            if cmd == "WATCH":
                return "OK " + self.watch(json.loads(arg))
            if cmd == "UNLOAD":
                self.unload()
                return "OK"
            if cmd in ("BEGIN", "STEP"):
                v = [float(x) for x in arg.split(";") if x.strip()]
                return self.begin(v) if cmd == "BEGIN" else self.step(v)
            if cmd == "END":
                self.end()
                return "OK"
            return f"ERROR unknown command {cmd}"
        except Exception as e:
            if self.args.verbose:
                traceback.print_exc()
            return f"ERROR {type(e).__name__}: {str(e).splitlines()[0] if str(e) else ''}"

    def serve(self):
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((self.args.host, self.args.port))
        srv.listen(1)
        log(f"ML server on {self.args.host}:{self.args.port}, device {self.device}"
            + (f" ({torch.cuda.get_device_name(0)})" if self.device.type == "cuda" else ""))
        while True:
            conn, addr = srv.accept()
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            log(f"client {addr[0]}:{addr[1]} connected")
            buf = b""
            try:
                while True:
                    data = conn.recv(65536)
                    if not data:
                        break
                    buf += data
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        line = line.decode(errors="replace").strip()
                        if not line:
                            continue
                        if not line.startswith(("STEP", "PING")):
                            log("<", line[:200])
                        reply = self.handle(line)
                        if not reply.startswith(("ACTION", "PONG")):
                            log(">", reply[:300])
                        conn.sendall((reply + "\n").encode())
            except OSError:
                pass
            conn.close()
            self.end()
            log("client disconnected")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--act-repo", default="/aurovas/ACT", help="clone of LiralabFe/ACT (liralab.utils.segmentator)")
    ap.add_argument("--root", default="", help="where the host Aurovas folder is mounted (container); empty = same paths")
    ap.add_argument("--host-root", default="", help="the Aurovas folder on the host (also sent by the panel)")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=5027)
    ap.add_argument("--frames", default="/dev/shm", help="folder of the JPEG shown by the panel")
    ap.add_argument("--device", default="cuda" if torch.cuda.is_available() else "cpu")
    ap.add_argument("--no-graph", action="store_true", help="no CUDA graph for the segmentation")
    ap.add_argument("--verbose", action="store_true")
    args = ap.parse_args()

    sys.path.insert(0, args.act_repo)
    os.chdir(args.act_repo)
    torch.backends.cudnn.benchmark = True
    Server(args).serve()


if __name__ == "__main__":
    main()
