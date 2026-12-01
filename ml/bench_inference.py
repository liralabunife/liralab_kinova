#!/usr/bin/env python3
"""Inference time of the Aurovas networks on this machine, without robot and ultrasound scanner.

What is measured (same code path as ACT/liralab/liralab_GUI.py):
  seg_aorta    Segmentator("HarDMSEG")   aorta,   1 class, sigmoid > 0.5
  seg_jugular  Segmentator("SeResNet50") jugular, FlexibleUNet efficientnet-b2, argmax
  act          lerobot ACTPolicy: image 3x256x256 (R = ultrasound, G = B = mask), state 6, action 4
  loop         one control step as in __run_aorta_force_control_app: video frame -> ROI -> segmentation
               -> diameter -> ACT -> action

Without trained weights the networks get random weights of the same architecture: the TIME is the same,
the masks / actions are meaningless. With --seg-aorta / --seg-jugular / --policy the real checkpoints are used.

  python3 ml/bench_inference.py --act-repo /root/ACT --video /root/ACT/VideoAorta.mp4
  python3 ml/bench_inference.py ... --device cpu --iters 30
"""

import argparse
import json
import os
import platform
import sys
import tempfile
import time

import cv2
import numpy as np
import torch

# ---------------------------------------------------------------------------------------------- helpers

def sync(device):
    if device.type == "cuda":
        torch.cuda.synchronize()


def stats(ms):
    a = np.asarray(ms, dtype=np.float64)
    return {"n": int(a.size), "mean_ms": float(a.mean()), "p50_ms": float(np.percentile(a, 50)),
            "p95_ms": float(np.percentile(a, 95)), "max_ms": float(a.max()), "hz": float(1000.0 / a.mean())}


def timeit(fn, device, iters, warmup):
    for _ in range(warmup):
        fn()
    sync(device)
    out = []
    for _ in range(iters):
        t0 = time.perf_counter()
        fn()
        sync(device)
        out.append((time.perf_counter() - t0) * 1000.0)
    return stats(out)


class Video:
    """Ultrasound stream from a file, looping (stands in for the capture card)."""

    def __init__(self, path):
        self.cap = cv2.VideoCapture(path)
        if not self.cap.isOpened():
            raise SystemExit(f"cannot open video {path}")

    def read(self):
        ok, frame = self.cap.read()
        if not ok:
            self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
            ok, frame = self.cap.read()
        return frame


def roi(frame):
    """Same crop as LiralabGUIControl.get_segmented_frame: 640x360, ROI 256x256 at (199, 59)."""
    frame = cv2.resize(frame, (640, 360))
    return frame[59:315, 199:455]


def diameter_mm(mask, pixel_to_mm=1.0 / 1.8):
    m = mask.astype(np.uint8)
    n, _ = cv2.connectedComponents(m)
    pts = cv2.findNonZero(m)
    if pts is None or n - 1 != 1:
        return 0.0
    (_, _), r = cv2.minEnclosingCircle(pts)
    return 2.0 * int(r) * pixel_to_mm


def gpu_mem_reset(device):
    if device.type == "cuda":
        torch.cuda.empty_cache()
        torch.cuda.reset_peak_memory_stats()


def gpu_mem_mb(device):
    return round(torch.cuda.max_memory_allocated() / 2**20, 1) if device.type == "cuda" else None


def cuda_graph(fn_on_static, fp16=False):
    """Capture fn_on_static() (fixed shapes) in a CUDA graph: one launch instead of hundreds of kernels."""
    side = torch.cuda.Stream()
    side.wait_stream(torch.cuda.current_stream())
    with torch.cuda.stream(side):
        for _ in range(3):
            with torch.autocast("cuda", dtype=torch.float16, enabled=fp16):
                fn_on_static()
    torch.cuda.current_stream().wait_stream(side)
    g = torch.cuda.CUDAGraph()
    with torch.cuda.graph(g):
        with torch.autocast("cuda", dtype=torch.float16, enabled=fp16):
            fn_on_static()
    return g.replay


# ------------------------------------------------------------------------------------------ networks

def make_segmentator(kind, weights, tmpdir):
    """The real Segmentator of ACT/liralab; random weights of the same architecture if none are given."""
    from liralab.utils.segmentator import Segmentator
    if not weights:
        if kind == "HarDMSEG":
            from segmentation_models.hardsmeg.HarDNet_MSEG.lib.HarDMSEG import HarDMSEG
            net = HarDMSEG()
        else:
            from monai.networks.nets import FlexibleUNet
            net = FlexibleUNet(in_channels=3, out_channels=2, backbone="efficientnet-b2", pretrained=False,
                               is_pad=False, pre_conv=None)
            net.segmentation_head = torch.nn.Conv2d(16, 3, kernel_size=1)
        weights = os.path.join(tmpdir, f"random_{kind}.pth")
        torch.save(net.state_dict(), weights)
    return Segmentator(weights, kind)


def make_act(args, device):
    from lerobot.configs.types import FeatureType, PolicyFeature
    from lerobot.policies.act.configuration_act import ACTConfig
    from lerobot.policies.act.modeling_act import ACTPolicy
    if args.policy:
        policy = ACTPolicy.from_pretrained(args.policy)
        policy.config.n_action_steps = args.n_action_steps or policy.config.n_action_steps
    else:
        cfg = ACTConfig(
            input_features={"observation.images.top": PolicyFeature(FeatureType.VISUAL, (3, 256, 256)),
                            "observation.state": PolicyFeature(FeatureType.STATE, (6,))},
            output_features={"action": PolicyFeature(FeatureType.ACTION, (4,))},
            pretrained_backbone_weights=None,        # no download: random weights
            chunk_size=args.chunk_size,
            n_action_steps=args.n_action_steps or args.chunk_size,
            device=device.type,
        )
        policy = ACTPolicy(cfg)
    policy.to(device).eval()
    policy.reset()
    return policy


# ------------------------------------------------------------------------------------------------ main

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--act-repo", default="/root/ACT", help="clone of LiralabFe/ACT (Segmentator, HarDMSEG)")
    ap.add_argument("--video", default="/root/ACT/VideoAorta.mp4")
    ap.add_argument("--device", default="cuda" if torch.cuda.is_available() else "cpu")
    ap.add_argument("--iters", type=int, default=200)
    ap.add_argument("--warmup", type=int, default=20)
    ap.add_argument("--seg-aorta", default="", help="HarD-MSEG weights (.pth); random if empty")
    ap.add_argument("--seg-jugular", default="", help="SeResNet50 / FlexibleUNet weights (.pth); random if empty")
    ap.add_argument("--policy", default="", help="lerobot ACT pretrained_model folder; random if empty")
    ap.add_argument("--chunk-size", type=int, default=100)
    ap.add_argument("--n-action-steps", type=int, default=0, help="0 = chunk size (lerobot default)")
    ap.add_argument("--no-fp16", action="store_true", help="skip the fp16 (autocast) forward timings")
    ap.add_argument("--threads", type=int, default=0, help="torch and OpenCV CPU threads (0 = library default)")
    ap.add_argument("--out", default="", help="write the results as JSON")
    args = ap.parse_args()

    sys.path.insert(0, args.act_repo)
    os.chdir(args.act_repo)
    device = torch.device(args.device)
    torch.backends.cudnn.benchmark = True
    torch.set_grad_enabled(False)
    if args.threads:
        torch.set_num_threads(args.threads)
        cv2.setNumThreads(args.threads)
    fp16 = device.type == "cuda" and not args.no_fp16
    it, wu = args.iters, args.warmup

    info = {"host": platform.node(), "machine": platform.machine(), "python": platform.python_version(),
            "torch": torch.__version__, "device": str(device),
            "gpu": torch.cuda.get_device_name(0) if device.type == "cuda" else None,
            "trained_weights": {"seg_aorta": bool(args.seg_aorta), "seg_jugular": bool(args.seg_jugular),
                                "policy": bool(args.policy)},
            "torch_threads": torch.get_num_threads(), "cv2_threads": cv2.getNumThreads(),
            "time": time.strftime("%Y-%m-%d %H:%M:%S")}
    print("=" * 78)
    print(" ".join(f"{k}={v}" for k, v in info.items() if k != "trained_weights"))
    print("trained weights:", info["trained_weights"], "(False = random weights, timing only)")
    print("=" * 78)

    video = Video(args.video)
    frames = [roi(video.read()) for _ in range(64)]          # pre-decoded, for the per-network timings
    res = {"info": info}
    tmp = tempfile.mkdtemp()

    # ---- capture: decode + resize + ROI (the capture card replaces this)
    res["capture"] = timeit(lambda: roi(video.read()), torch.device("cpu"), it, 5)

    # ---- segmentation
    for name, kind, w in (("seg_aorta", "HarDMSEG", args.seg_aorta), ("seg_jugular", "SeResNet50", args.seg_jugular)):
        gpu_mem_reset(device)
        seg = make_segmentator(kind, w, tmp)
        seg.model.to(device)
        seg.device = device
        k = [0]

        def pipeline():                                       # transform + forward + mask to numpy
            k[0] += 1
            return seg.get_segmented_mask(frames[k[0] % len(frames)])
        r = {"pipeline": timeit(pipeline, device, it, wu)}
        x = seg.transform(image=frames[0])["image"].unsqueeze(0).to(device)
        r["forward_fp32"] = timeit(lambda: seg.model(x), device, it, wu)
        if fp16:
            def f16():
                with torch.autocast("cuda", dtype=torch.float16):
                    seg.model(x)
            r["forward_fp16"] = timeit(f16, device, it, wu)
        if device.type == "cuda":
            for tag, half in (("forward_cudagraph_fp32", False), ("forward_cudagraph_fp16", True)):
                try:
                    r[tag] = timeit(cuda_graph(lambda: seg.model(x), half), device, it, wu)
                except Exception as e:
                    print(f"  {name} {tag}: not possible ({type(e).__name__}: {str(e)[:80]})")
        mask = seg.get_segmented_mask(frames[0])
        r["postprocess"] = timeit(lambda: diameter_mm(mask), torch.device("cpu"), it, 5)
        r["params_M"] = round(sum(p.numel() for p in seg.model.parameters()) / 1e6, 2)
        r["gpu_peak_MB"] = gpu_mem_mb(device)
        res[name] = r
        del seg

    # ---- ACT
    gpu_mem_reset(device)
    policy = make_act(args, device)
    img = torch.rand(1, 3, 256, 256, device=device)
    state = torch.rand(1, 6, device=device)
    batch = {"observation.images.top": img, "observation.state": state}
    r = {"chunk_size": policy.config.chunk_size, "n_action_steps": policy.config.n_action_steps,
         "params_M": round(sum(p.numel() for p in policy.parameters()) / 1e6, 2)}
    r["chunk_fp32"] = timeit(lambda: policy.predict_action_chunk(batch), device, it, wu)
    if fp16:
        def c16():
            with torch.autocast("cuda", dtype=torch.float16):
                policy.predict_action_chunk(batch)
        r["chunk_fp16"] = timeit(c16, device, it, wu)
    if device.type == "cuda":
        from lerobot.utils.constants import OBS_IMAGES
        gbatch = dict(batch)
        gbatch[OBS_IMAGES] = [batch["observation.images.top"]]
        for tag, half in (("chunk_cudagraph_fp32", False), ("chunk_cudagraph_fp16", True)):
            try:
                r[tag] = timeit(cuda_graph(lambda: policy.model(gbatch), half), device, it, wu)
            except Exception as e:
                print(f"  act {tag}: not possible ({type(e).__name__}: {str(e)[:80]})")
    policy.reset()
    r["select_action"] = timeit(lambda: policy.select_action(batch), device, max(it, 2 * policy.config.n_action_steps), wu)
    r["gpu_peak_MB"] = gpu_mem_mb(device)
    res["act"] = r

    # ---- full control step (as the GUI): capture -> ROI -> segmentation -> diameter -> ACT
    seg = make_segmentator("HarDMSEG", args.seg_aorta, tmp)
    seg.model.to(device)
    seg.device = device
    for label, n_steps in (("loop_replan_every_step", 1), ("loop_chunk", policy.config.n_action_steps)):
        policy.config.n_action_steps = n_steps
        policy.reset()
        parts = {"capture": [], "segmentation": [], "post": [], "  post.diameter": [], "  post.compose": [],
                 "  post.to_gpu": [], "policy": [], "total": []}

        def step(record=True):
            t0 = time.perf_counter()
            f = roi(video.read())
            t1 = time.perf_counter()
            m = seg.get_segmented_mask(f)
            t2 = time.perf_counter()
            mask255 = m * 255.0
            d = diameter_mm(mask255)
            ta = time.perf_counter()
            g = cv2.resize(f, (256, 256))[:, :, 0]
            m8 = mask255.astype(np.uint8)
            rgb = np.ascontiguousarray(np.stack([g, m8, m8], axis=2))
            tb = time.perf_counter()
            im = torch.from_numpy(rgb).to(device).permute(2, 0, 1).unsqueeze(0).float().div_(255.0)
            st = torch.tensor([[0.0, 0.0, 0.0, 0.0, 0.0, 5.0]], device=device)
            sync(device)
            t3 = time.perf_counter()
            a = policy.select_action({"observation.images.top": im, "observation.state": st})
            a = a.cpu().numpy()                              # the action goes to the socket
            t4 = time.perf_counter()
            if record:
                for k, v in zip(parts, (t1 - t0, t2 - t1, t3 - t2, ta - t2, tb - ta, t3 - tb, t4 - t3, t4 - t0)):
                    parts[k].append(v * 1000.0)
            return d, a
        for _ in range(wu):
            step(False)
        n = max(it, 3 * n_steps)
        for _ in range(n):
            step()
        res[label] = {"n_action_steps": n_steps, **{k: stats(v) for k, v in parts.items()}}

    # ------------------------------------------------------------------------------------------ report
    def line(name, s):
        print(f"  {name:28s} mean {s['mean_ms']:7.2f} ms  p50 {s['p50_ms']:7.2f}  p95 {s['p95_ms']:7.2f}"
              f"  max {s['max_ms']:7.2f}   -> {s['hz']:7.1f} Hz")

    print("\nCapture (video decode + 640x360 + ROI)")
    line("capture", res["capture"])
    for name in ("seg_aorta", "seg_jugular"):
        r = res[name]
        print(f"\n{name}  ({r['params_M']} M parameters, GPU peak {r['gpu_peak_MB']} MB)")
        line("Segmentator.get_segmented_mask", r["pipeline"])
        line("forward fp32", r["forward_fp32"])
        for tag, lab in (("forward_fp16", "forward fp16 (autocast)"), ("forward_cudagraph_fp32", "forward CUDA graph fp32"),
                         ("forward_cudagraph_fp16", "forward CUDA graph fp16")):
            if tag in r:
                line(lab, r[tag])
        line("diameter (cv2, CPU)", r["postprocess"])
    r = res["act"]
    print(f"\nACT  ({r['params_M']} M parameters, chunk {r['chunk_size']}, n_action_steps {r['n_action_steps']},"
          f" GPU peak {r['gpu_peak_MB']} MB)")
    line("predict_action_chunk fp32", r["chunk_fp32"])
    for tag, lab in (("chunk_fp16", "predict_action_chunk fp16"), ("chunk_cudagraph_fp32", "chunk CUDA graph fp32"),
                     ("chunk_cudagraph_fp16", "chunk CUDA graph fp16")):
        if tag in r:
            line(lab, r[tag])
    line("select_action (amortized)", r["select_action"])
    for label in ("loop_replan_every_step", "loop_chunk"):
        r = res[label]
        print(f"\nControl step, ACT n_action_steps = {r['n_action_steps']}")
        for k in parts:
            line(k, r[k])
    print()

    if args.out:
        os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
        with open(args.out, "w") as f:
            json.dump(res, f, indent=1)
        print("results:", args.out)


if __name__ == "__main__":
    main()
