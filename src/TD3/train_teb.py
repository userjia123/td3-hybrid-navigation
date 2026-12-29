#!/usr/bin/env python3
"""Train the TD3 via-point actor on executed ROS Noetic / Gazebo TEB rollouts."""
import argparse
from contextlib import nullcontext
import json
import os
from pathlib import Path
import random
import subprocess
import sys
import tempfile

import torch
from torch.utils.tensorboard import SummaryWriter

from guide_td3 import TD3
from guide_rollout import read_rollout

ROOT = Path(__file__).resolve().parents[2]


def options():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--run-dir", type=Path, default=ROOT/"guide_runs/default")
    p.add_argument("--episodes", type=int, default=500, help="Total training episodes including resumed work")
    p.add_argument("--batch-size", type=int, help="Replay batch size (64)")
    p.add_argument("--warmup", type=int, help="Collected decisions before optimization (128)")
    p.add_argument("--updates-per-step", type=int, help="Gradient steps per new sample (1)")
    p.add_argument("--eval-every", type=int, default=25, help="Zero disables evaluation")
    p.add_argument("--noise", type=float, help="Initial Gaussian exploration sigma (0.25)")
    p.add_argument("--decay-episodes", type=int, help="Exploration decay duration (300)")
    p.add_argument("--seed", type=int, help="Policy and scenario seed (43)")
    p.add_argument("--device", choices=["auto","cpu","cuda"], default="auto")
    p.add_argument("--keep-trials", action="store_true", help="Keep every raw ROS log and trace")
    p.add_argument("--resume", action="store_true", help="Restore this run's latest.npz")
    p.add_argument("--eval-only", type=Path, metavar="ACTOR", help="Evaluate an exported actor without updates")
    a = p.parse_args()
    defaults = dict(seed=43, noise=.25, batch_size=64, warmup=128,
                    updates_per_step=1, decay_episodes=300)
    a.run_dir = a.run_dir.resolve()
    if a.resume:
        manifest = a.run_dir/"config.json"
        if not manifest.is_file():
            p.error("Resume needs config.json and latest.npz in --run-dir")
        defaults.update(json.loads(manifest.read_text()))
    for key in ("seed","noise","batch_size","warmup","updates_per_step","decay_episodes"):
        if getattr(a,key) is None:
            setattr(a,key,defaults[key])
    if (min(a.episodes,a.batch_size,a.updates_per_step,a.decay_episodes)<1 or
            not 0<=a.warmup<=100000 or a.batch_size>100000 or not 0<=a.noise<=1 or
            a.eval_every<0 or not 0<=a.seed<2**31 or (a.resume and a.eval_only)):
        p.error("Invalid training options")
    if a.device=="auto":
        a.device = "cuda" if torch.cuda.is_available() else "cpu"
    if a.device=="cuda" and not torch.cuda.is_available():
        p.error("CUDA requested but not available in this PyTorch environment")
    return a


def training_case(episode, seed):
    rng = random.Random(seed+episode)
    # Keep a reproducible mix of crossings and persistent obstructions.
    sc = "cross" if episode % 3 == 2 else "stop"
    return dict(scenario=sc, mirror=episode%4 in (2,3),
                speed=round(rng.uniform(.125,.195), 4),
                shift_x=round(rng.uniform(-.13,.13), 4),
                stop_y=round(rng.uniform(-.10,.10), 4) if sc=="stop" else 0.)


def record(args, writer, kind, episode, metrics):
    row = dict(kind=kind, episode=episode, **metrics)
    line = json.dumps(row, allow_nan=False)
    with (args.run_dir/"metrics.jsonl").open("a",encoding="utf8") as f:
        f.write(line+"\n")
    for key, value in metrics.items():
        if isinstance(value,(int,float)):
            writer.add_scalar(kind+"/"+key, value, episode)
    writer.flush()
    print(line, flush=True)


def rollout(args, model, digest, episode, case, noise, label):
    # Each rollout has private ROS and Gazebo masters. Keep large per-trial
    # files off persistent storage by default, especially on cloud instances.
    prefix = f"{label}-{episode:06d}-"
    opts = dict(prefix=prefix, dir=str(args.run_dir))
    folder = (nullcontext(tempfile.mkdtemp(**opts)) if args.keep_trials
              else tempfile.TemporaryDirectory(**opts))
    with folder as folder_name:
        base = Path(folder_name)
        trial = base/"trial"
        cmd = [sys.executable, str(ROOT/"scripts/dynamic_crossing.py"), "td3-teb", str(trial),
               "--guide-model", str(model), "--long", "--timeout", "45",
               "--scenario", case["scenario"], "--speed", str(case["speed"]),
               "--shift-x", str(case.get("shift_x", 0)), "--stop-y", str(case.get("stop_y", 0)),
               "--guide-seed", str((args.seed+episode) % 2**31), "--guide-noise", str(noise)]
        if case["mirror"]:
            cmd.append("--mirror")
        print(f"Starting {prefix} {case} exploration={noise:.3f}", flush=True)
        env = dict(os.environ, ROS_LOG_DIR=str(base/"ros"))
        proc = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                              text=True, env=env)
        if proc.returncode:
            log = trial/"launch.log"
            tail = log.read_text(errors="replace")[-3000:] if log.exists() else ""
            raise RuntimeError(proc.stdout[-1800:]+"\n"+tail)
        samples, metrics = read_rollout(trial, digest)
        metrics.update(case, actor_sha256=digest, noise=noise)
        if args.keep_trials:
            metrics["trace"] = str(trial.relative_to(args.run_dir))
        return samples, metrics


def evaluate(args, writer, model, digest, episode):
    trials = []
    for i, (sc, mirror, speed) in enumerate([("stop",False,.14), ("stop",True,.14),
                                             ("cross",False,.18)]):
        case = dict(scenario=sc, mirror=mirror, speed=speed)
        _, info = rollout(args, model, digest, episode, case, 0., "eval"+str(i))
        record(args, writer, "eval"+str(i), episode, info)
        trials.append(info)
    metrics = dict(goals=sum(t["goal"] for t in trials), contacts=sum(t["contact"] for t in trials),
                   early_bypasses=sum(t["early"] and t["guided"]>0 for t in trials[:2]),
                   policy_starts=sum(t["policy_starts"] for t in trials),
                   wait_limit_starts=sum(t["wait_limit_starts"] for t in trials),
                   motion_blocks=sum(t["motion_blocks"] for t in trials),
                   mean_return=sum(t["return_sum"] for t in trials)/len(trials))
    record(args, writer, "evaluation", episode, metrics)
    return (metrics["goals"], -metrics["contacts"], metrics["early_bypasses"], metrics["mean_return"])


def main():
    args = options()
    if args.run_dir.exists() and not args.resume and any(args.run_dir.iterdir()):
        raise SystemExit("Choose an empty --run-dir or use --resume for an existing training run.")
    args.run_dir.mkdir(exist_ok=True, parents=True)
    latest = args.run_dir/"latest.npz"
    if args.resume and not latest.is_file():
        raise SystemExit("Missing checkpoint: " + str(latest))
    torch.set_num_threads(1)
    torch.manual_seed(args.seed)
    print(f"Guide run {args.run_dir} on {args.device}", flush=True)
    if args.eval_only:
        from teb_guidance.learned import GuideActor
        model = args.eval_only.resolve()
        digest = GuideActor(model).digest
        with SummaryWriter(str(args.run_dir/"events")) as writer:
            evaluate(args, writer, model, digest, 0)
        return

    agent = TD3(args.device)
    actor = args.run_dir/"actor.npz"
    start, best = 0, None
    config = {k:getattr(args,k) for k in ("seed", "noise", "batch_size", "warmup",
                                          "updates_per_step", "decay_episodes")}
    if args.resume:
        meta = agent.restore(latest)
        start = meta["episode"]
        best = tuple(meta["best"]) if meta["best"] is not None else None
        if config != meta["config"]:
            raise SystemExit("Resume with the original training options: "+str(meta["config"]))
        if args.episodes <= start:
            raise SystemExit(f"Already trained {start} episodes. Increase --episodes to continue.")
        print("Resumed", start, "episodes,", agent.samples, "samples,", agent.updates, "updates")
    else:
        (args.run_dir/"config.json").write_text(json.dumps(config, indent=2)+"\n")
    digest = agent.export(actor)
    with SummaryWriter(str(args.run_dir/"events")) as writer:
        for episode in range(start+1, args.episodes+1):
            noise = args.noise*max(.20, 1.-(episode-1)/args.decay_episodes)
            case = training_case(episode, args.seed)
            samples, stats = rollout(args, actor, digest, episode, case, noise, "train")
            for transition in samples:
                agent.add(*transition)
            if agent.samples >= max(args.warmup, args.batch_size):
                for _ in range(len(samples)*args.updates_per_step):
                    stats.update(agent.update(args.batch_size))
            digest = agent.export(actor)
            stats.update(total_samples=agent.samples, critic_updates=agent.updates,
                         actor_updates=agent.updates//2, exported_sha256=digest)
            record(args, writer, "train", episode, stats)
            meta = dict(episode=episode, config=config, best=best)
            agent.save(latest, meta)
            if args.eval_every and episode % args.eval_every == 0:
                score = evaluate(args, writer, actor, digest, episode)
                if best is None or score > best:
                    best = score
                    agent.export(args.run_dir/"best.npz")
                    meta["best"] = best
                    agent.save(latest, meta)
    if agent.updates < 2:
        print("No actor updates yet. Extend this run or reduce the warmup and batch size for a smoke test.")
    print("Exported", actor, digest, flush=True)


if __name__ == "__main__":
    main()
