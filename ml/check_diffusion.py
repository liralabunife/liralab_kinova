#!/usr/bin/env python3
"""Diffusion policy: do the faster samplers give the same actions as the one of the training? And how long is a step?

Recorded episodes (datasets/<name>: CSV + image/img_N.png of the C++) are played to the policy as in a force-control run
(ml_server.py: image = [R: ultrasound, G = B: mask], state = position from the first pose + forces), the same observations
for every sampler, a few seeds each (the samplers start from random noise). For every step and action component:

  spread   std of the actions of the reference sampler between its seeds: how much the policy itself varies
  shift    |mean of a sampler - mean of the reference| (RMS over the steps)
  floor    the shift two sets of seeds of the same sampler would have: spread * sqrt(2 / seeds)

A shift close to the floor: the sampler is not distinguishable from the reference on these data.
The recorded images are the ROI the C++ saves, not the live frame of the ML server: good to compare samplers with each
other, not to judge the policy. Nothing moves: no robot, no panel.

  python3 ml/check_diffusion.py --policy /aurovas/models/policy/3_AAA_DP/checkpoints/050000/pretrained_model \\
      --seg /aurovas/models/seg_aorta/HarD-MSEG-best_v3.pth --episodes /aurovas/datasets/episode_20261202_103513
"""

import argparse
import csv
import json
import os
import sys
import time

import cv2
import numpy as np
import torch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ml_server as S  # noqa: E402


def observations(folder, seg, max_steps):
    """[(image 1x3x256x256, state 1x6)] of a recorded episode, as Server.step builds them."""
    name = os.path.basename(folder.rstrip("/"))
    with open(os.path.join(folder, name + ".csv")) as f:
        rows = list(csv.DictReader(f))[:max_steps or None]
    keys = ["x", "y", "z", "r11", "r12", "r13", "r21", "r22", "r23", "r31", "r32", "r33"]
    T_0_initial = np.linalg.inv(S.pose_matrix([float(rows[0][k]) for k in keys]))
    out = []
    for r in rows:
        img = cv2.imread(os.path.join(folder, "image", r["image"]))
        mask255 = (seg.mask(img) * 255.0).astype(np.uint8)
        roi = cv2.resize(img, (256, 256))
        im = np.stack([roi[:, :, 0], mask255, mask255], axis=2)
        im = torch.from_numpy(im).permute(2, 0, 1).unsqueeze(0).float().div_(255.0)
        T = T_0_initial @ S.pose_matrix([float(r[k]) for k in keys])
        st = np.concatenate([T[:3, 3], [float(r["xForce"]), float(r["yForce"]), float(r["zForce"])]]).astype(np.float32)
        out.append((im, torch.from_numpy(st).unsqueeze(0)))
    return out


def run(policy, obs, seed):
    """Actions of one run (steps x 4) and the time of every step (ms)."""
    torch.manual_seed(seed)
    policy.reset()
    acts, ms = [], []
    for im, st in obs:
        torch.cuda.synchronize()
        t = time.perf_counter()
        acts.append(policy.act(im, st, S.DEFAULTS["task"]))
        torch.cuda.synchronize()
        ms.append((time.perf_counter() - t) * 1000)
    return np.array(acts), np.array(ms)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--act-repo", default="/aurovas/ACT")
    ap.add_argument("--policy", required=True, help="pretrained_model folder of a diffusion policy")
    ap.add_argument("--seg", required=True, help="HarD-MSEG weights")
    ap.add_argument("--episodes", nargs="+", required=True)
    ap.add_argument("--samplers", default="DDPM-100,DDIM-16,DDIM-10", help="the first is the reference")
    ap.add_argument("--seeds", type=int, default=5)
    ap.add_argument("--max-steps", type=int, default=0, help="steps per episode (0 = all)")
    ap.add_argument("--out", default="", help="write the results as JSON")
    a = ap.parse_args()
    sys.path.insert(0, a.act_repo)
    os.chdir(a.act_repo)
    torch.backends.cudnn.benchmark = True
    dev = torch.device("cuda")
    tmp = "/tmp/aurovas_ml"
    os.makedirs(tmp, exist_ok=True)

    seg = S.Seg(a.seg, "HarDMSEG", dev, tmp)
    pol = S.Policy(a.policy, dev, tmp)
    if pol.kind != "diffusion":
        sys.exit(f"{a.policy}: {pol.kind}, not a diffusion policy")
    print("policy:", pol.desc, flush=True)
    samplers = a.samplers.split(",")
    names = ["x mm", "y mm", "z mm", "fz N"]
    scale = np.array([1000.0, 1000.0, 1000.0, 1.0])          # actions: m, m, m, N
    result = {"policy": a.policy, "seg": a.seg, "seeds": a.seeds, "episodes": {}}

    for ep in a.episodes:
        obs = observations(ep, seg, a.max_steps)
        print(f"\n== {os.path.basename(ep.rstrip('/'))}: {len(obs)} steps", flush=True)
        acts, times = {}, {}
        for sp in samplers:
            pol.set_sampler(sp)
            runs = [run(pol, obs, seed) for seed in range(a.seeds)]
            acts[sp] = np.stack([r[0] for r in runs]) * scale    # seeds x steps x 4
            times[sp] = np.concatenate([r[1] for r in runs])
            print(f"  {sp:9s} step: median {np.median(times[sp]):6.1f} ms, max {times[sp].max():6.1f} ms "
                  f"(a chunk every {pol.policy.config.n_action_steps} steps)", flush=True)
        ref = acts[samplers[0]]
        spread = ref.std(axis=0).mean(axis=0)
        rng = ref.mean(axis=0).max(axis=0) - ref.mean(axis=0).min(axis=0)
        print(f"  {'':9s} " + "  ".join(f"{n:>16s}" for n in names))
        print(f"  {'range':9s} " + "  ".join(f"{v:16.2f}" for v in rng) + "   (of the reference mean, over the episode)")
        print(f"  {'spread':9s} " + "  ".join(f"{v:16.2f}" for v in spread) + f"   ({samplers[0]} between seeds)")
        floor = spread * np.sqrt(2.0 / a.seeds)
        print(f"  {'floor':9s} " + "  ".join(f"{v:16.2f}" for v in floor) + "   (shift expected from the seeds alone)")
        res = {"steps": len(obs), "range": rng.tolist(), "spread": spread.tolist(), "floor": floor.tolist(), "samplers": {}}
        for sp in samplers[1:]:
            shift = np.sqrt(((acts[sp].mean(axis=0) - ref.mean(axis=0)) ** 2).mean(axis=0))
            own = acts[sp].std(axis=0).mean(axis=0)
            print(f"  {sp:9s} " + "  ".join(f"{s:7.2f} (sd {o:5.2f})" for s, o in zip(shift, own)) + "   shift (its spread)")
            res["samplers"][sp] = {"shift": shift.tolist(), "spread": own.tolist()}
        for sp in samplers:
            res["samplers"].setdefault(sp, {}).update({"ms_median": float(np.median(times[sp])), "ms_max": float(times[sp].max())})
        result["episodes"][os.path.basename(ep.rstrip("/"))] = res
    if a.out:
        with open(a.out, "w") as f:
            json.dump(result, f, indent=1)


if __name__ == "__main__":
    main()
