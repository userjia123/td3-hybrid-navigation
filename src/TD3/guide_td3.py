"""TD3 learner for the TEB guide. No ROS dependencies, velocities or legacy weights."""
from copy import deepcopy
import json
import os
from pathlib import Path
import sys

import numpy as np
import torch
from torch import nn
from torch.nn import functional as F

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"nav_global_planner/src"))
from teb_guidance.learned import ACT, HIDDEN, OBS, SCHEMA, GuideActor


def mlp(inputs, outputs):
    return nn.Sequential(nn.Linear(inputs, HIDDEN), nn.ReLU(),
                         nn.Linear(HIDDEN, HIDDEN), nn.ReLU(),
                         nn.Linear(HIDDEN, outputs))


class TD3:
    def __init__(self, device="cpu", capacity=100000):
        self.device = torch.device(device)
        self.actor = nn.Sequential(*mlp(OBS, ACT), nn.Tanh()).to(device)
        self.critics = nn.ModuleList([mlp(OBS+ACT, 1), mlp(OBS+ACT, 1)]).to(device)
        self.target = deepcopy(self.actor).requires_grad_(False)
        self.target_q = deepcopy(self.critics).requires_grad_(False)
        self.opt_pi = torch.optim.Adam(self.actor.parameters(), lr=3e-4)
        self.opt_q = torch.optim.Adam(self.critics.parameters(), lr=3e-4)
        self.modules = ("actor", "critics", "target", "target_q", "opt_pi", "opt_q")
        self.memory = torch.empty((capacity, OBS*2+ACT+2), dtype=torch.float32)
        self.samples = self.updates = 0

    def add(self, state, action, reward, done, next_state):
        # Store the requested action, including rejected proposals. The guard
        # is part of the environment and its interventions affect the reward.
        row = torch.as_tensor(np.r_[state, action, reward, done, next_state], dtype=torch.float32)
        if row.shape != self.memory[0].shape or not torch.isfinite(row).all():
            raise ValueError("Invalid transition")
        self.memory[self.samples % len(self.memory)].copy_(row)
        self.samples += 1

    def update(self, batch_size):
        n = min(self.samples, len(self.memory))
        if n < batch_size:
            raise ValueError("Replay buffer is too small")
        b = self.memory[torch.randint(n, (batch_size,))].to(self.device)
        s, a, reward, done, ns = torch.split(b, [OBS, ACT, 1, 1, OBS], dim=1)
        with torch.no_grad():
            noise = (.20*torch.randn_like(a)).clamp(-.50, .50)
            next_action = (self.target(ns)+noise).clamp(-1., 1.)
            sa = torch.cat([ns, next_action], dim=1)
            value = torch.minimum(self.target_q[0](sa), self.target_q[1](sa))
            y = reward + .98*(1.-done)*value
        sa = torch.cat([s, a], dim=1)
        q_loss = sum(F.mse_loss(q(sa), y) for q in self.critics)
        self.opt_q.zero_grad(set_to_none=True)
        q_loss.backward()
        nn.utils.clip_grad_norm_(self.critics.parameters(), 10., error_if_nonfinite=True)
        self.opt_q.step()
        self.updates += 1
        stats = {"critic_loss": q_loss.item()}
        if self.updates % 2 == 0:
            self.critics.requires_grad_(False)
            loss = -self.critics[0](torch.cat([s, self.actor(s)], dim=1)).mean()
            self.opt_pi.zero_grad(set_to_none=True)
            loss.backward()
            nn.utils.clip_grad_norm_(self.actor.parameters(), 10., error_if_nonfinite=True)
            self.opt_pi.step()
            self.critics.requires_grad_(True)
            with torch.no_grad():
                for model, target in [(self.actor, self.target), (self.critics, self.target_q)]:
                    for p, tp in zip(model.parameters(), target.parameters()):
                        tp.lerp_(p, .005)
            stats["actor_loss"] = loss.item()
        return stats

    def export(self, path):
        # The ROS process loads this small, versioned, numeric-only archive.
        weights = {"schema": SCHEMA}
        for i, layer in enumerate(self.actor[::2]):
            weights[f"w{i}"] = layer.weight.detach().cpu().numpy()
            weights[f"b{i}"] = layer.bias.detach().cpu().numpy()
        tmp = path.with_suffix(".tmp.npz")
        np.savez(tmp, **weights)
        check = GuideActor(tmp)
        probe = torch.linspace(-1., 1., OBS, device=self.device)
        with torch.no_grad():
            expected = self.actor(probe).cpu().numpy()
        if not np.allclose(check(probe.cpu().numpy()), expected, atol=2e-5):
            raise RuntimeError("Exported actor does not match the training network")
        os.replace(tmp, path)
        return check.digest

    def save(self, path, metadata):
        data = {name:getattr(self, name).state_dict() for name in self.modules}
        data.update(schema=SCHEMA, metadata=metadata, samples=self.samples, updates=self.updates,
                    capacity=len(self.memory), replay=self.memory[:self.samples].clone(),
                    cpu_rng=torch.get_rng_state(),
                    gpu_rng=torch.cuda.get_rng_state(self.device) if self.device.type=="cuda" else None)
        # Keep both the optimizer and the replay portable across PyTorch
        # releases. Only JSON and numeric arrays are needed at restore time.
        arrays = {}
        def encode(value):
            if not torch.is_tensor(value):
                raise TypeError(type(value).__name__)
            key = "tensor_" + str(len(arrays))
            arrays[key] = value.detach().cpu().numpy()
            return {"tensor_key": key}
        manifest = json.dumps(data, default=encode, allow_nan=False)
        tmp = path.with_suffix(".tmp.npz")
        np.savez(tmp, manifest=manifest, **arrays)
        os.replace(tmp, path)

    def restore(self, path):
        with np.load(path, allow_pickle=False) as archive:
            def decode(value):
                if set(value) == {"tensor_key"}:
                    return torch.from_numpy(archive[value["tensor_key"]])
                return value
            data = json.loads(str(archive["manifest"]), object_hook=decode)
        if data["schema"] != SCHEMA or data["capacity"] != len(self.memory):
            raise ValueError("Guide schema or replay capacity mismatch")
        for name in ("opt_pi", "opt_q"):
            data[name]["state"] = {int(k):v for k,v in data[name]["state"].items()}
            for group in data[name]["param_groups"]:
                group["betas"] = tuple(group["betas"])
        for name in self.modules:
            getattr(self, name).load_state_dict(data[name])
        self.samples, self.updates = data["samples"], data["updates"]
        self.memory[:self.samples].copy_(data["replay"])
        torch.set_rng_state(data["cpu_rng"])
        if self.device.type=="cuda" and data["gpu_rng"] is not None:
            torch.cuda.set_rng_state(data["gpu_rng"], self.device)
        return data["metadata"]
