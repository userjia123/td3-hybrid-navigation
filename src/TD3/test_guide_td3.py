"""Offline guide tests. Run directly with the trainer's Python environment."""
from pathlib import Path
import json
import tempfile
import unittest

import numpy as np
import torch

from guide_td3 import ACT, OBS, TD3, GuideActor
from guide_rollout import read_rollout
from teb_guidance import Route
from teb_guidance.learned import LearnedSupervisor, decision_counts


class DecisionTest(unittest.TestCase):
    def setUp(self):
        self.plan = np.column_stack((np.linspace(-2.5, 3.6, 241), np.zeros(241)))
        self.action = [1., .7, .3]
        self.agent = LearnedSupervisor(Route(self.plan), lambda obs: self.action)

    def scan(self, step, y=0., walls=()):
        angle = np.linspace(1.70, 4.57, 20)
        hits = [np.column_stack((.18*np.cos(angle), y+.18*np.sin(angle)))]
        for where in walls:
            hits.append(np.column_stack((np.linspace(-.90,.90,60), np.full(60,where))))
        self.agent.update(step/10, (-1.28,0.,0.), np.vstack(hits), self.plan)
        return self.agent.sample

    def test_policy_cannot_force_a_moving_crossing(self):
        results = []
        for i in range(130):
            sample = self.scan(i, -.90+.014*i)
            if sample:
                self.assertEqual(len(sample["obs"]), OBS)
                results.append(sample["result"])
        self.assertTrue(results)
        self.assertEqual(set(results), {"motion_guard"})
        self.assertEqual(self.agent.state, "FOLLOW")
        self.assertFalse(self.agent.via_points())

    def test_policy_can_wait_then_choose_either_side(self):
        for sign in [-1, 1]:
            self.setUp()
            self.action = [-1.,sign*.7,.5]
            for i in range(14):
                self.scan(i)
            self.assertEqual(self.agent.state, "YIELD")
            self.action[0] = 1.
            for i in range(14,18):
                self.scan(i)
            self.assertEqual(self.agent.state, "BYPASS")
            self.assertEqual(self.agent.side, sign)
            self.assertAlmostEqual(self.agent.return_distance, 1.08)
            self.assertGreater(self.agent.offset * sign, .5)
            self.action[1] *= -1
            for i in range(18,25):
                self.scan(i)
            self.assertEqual(self.agent.side, sign)

    def test_wait_is_bounded_for_a_stationary_obstacle(self):
        self.action = [-.9, .45, -.5]
        actions = []
        for i in range(38):
            sample = self.scan(i)
            if sample:
                actions.append((i/10, sample))
        self.assertEqual(self.agent.state, "BYPASS")
        self.assertAlmostEqual(self.agent.return_distance, .88)
        self.assertEqual(decision_counts(actions), dict(policy_starts=0, wait_limit_starts=1,
                                                       motion_blocks=0))
        self.assertLessEqual(next(t for t,s in actions if s["result"]=="guided"), 2.9)

    def test_blocked_detours_and_rule_fallback(self):
        results = []
        for i in range(21):
            sample = self.scan(i, walls=[.65,-.65])
            if sample:
                results.append(sample["result"])
        self.assertIn("blocked", results)
        self.assertEqual(self.agent.state, "YIELD")
        for i in range(21,26):
            sample = self.scan(i, walls=[.65])
            if sample:
                results.append(sample["result"])
        self.assertIn("rule_fallback", results)
        self.assertEqual(self.agent.side,-1)


class RolloutTest(unittest.TestCase):
    def test_terminal_and_command_credits(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            obs = [0.]*OBS
            sample = dict(action=[1., .4, .1], result="guided", stable=True, obs=obs)
            (path/"guide_actions.json").write_text(json.dumps([
                [.1, dict(sample, result="motion_guard", stable=False)], [.4, sample]]))
            header = "t,x,y,yaw,ox,oy,path_error,v,w,map_yaw"
            trace = [f"{i/10},{i*.02},0,0,1,0,0,.2,0,0" for i in range(10)]
            (path/"trace.csv").write_text("\n".join([header]+trace))
            summary = dict(mode="td3-teb", clock="gazebo", guide_sha256="hash", guide_calls=2,
                           guided_actions=1, rule_fallbacks=0, guides=2, stable_s=None, time=.9,
                           remaining_m=None, contacts=[], outcome="goal")
            scores = []
            for result in ("goal","timeout","contact"):
                (path/"summary.json").write_text(json.dumps(dict(summary, outcome=result)))
                transitions, info = read_rollout(path, "hash")
                scores.append(info["return_sum"])
                self.assertEqual([t[3] for t in transitions],[False,True])
                self.assertEqual(transitions[0][4], obs)
                self.assertEqual((info["policy_starts"],info["motion_blocks"]),(1,1))
            self.assertGreater(scores[0],scores[1])
            self.assertGreater(scores[1],scores[2])
            with self.assertRaises(ValueError):
                read_rollout(path, "other")


class TrainingTest(unittest.TestCase):
    def setUp(self):
        torch.set_num_threads(1)
        torch.manual_seed(19)
        self.net = TD3("cpu", capacity=12)
        rng = np.random.default_rng(19)
        for i in range(17):
            self.net.add(rng.normal(size=OBS), rng.uniform(-1.,1.,ACT), .2,
                         i%4==3, rng.normal(size=OBS))

    def test_delayed_actor_and_resumed_update(self):
        before = [p.detach().clone() for p in self.net.actor.parameters()]
        self.assertNotIn("actor_loss", self.net.update(8))
        self.assertTrue(all(torch.equal(a,b) for a,b in zip(before,self.net.actor.parameters())))
        self.assertIn("actor_loss", self.net.update(8))
        self.assertTrue(any(not torch.equal(a,b) for a,b in zip(before,self.net.actor.parameters())))
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/"latest.npz"
            self.net.save(path, {"episode": 1})
            self.net.update(8)
            self.net.update(8)
            restored = TD3("cpu", capacity=12)
            self.assertEqual(restored.restore(path), {"episode":1})
            self.assertEqual((restored.samples,restored.updates),(17,2))
            self.assertTrue(torch.equal(restored.memory,self.net.memory))
            restored.update(8)
            restored.update(8)
            for name in ("actor","critics","target","target_q"):
                for a,b in zip(getattr(restored,name).parameters(),getattr(self.net,name).parameters()):
                    self.assertTrue(torch.equal(a,b),name)

    def test_export_and_wrong_schema(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/"actor.npz"
            self.net.update(8)
            self.net.update(8)
            digest = self.net.export(path)
            deploy = GuideActor(path)
            self.assertEqual(digest, deploy.digest)
            obs = torch.rand(24,OBS)*2.-1.
            pred = self.net.actor(obs).detach().numpy()
            np.testing.assert_allclose(pred, [deploy(r.numpy()) for r in obs], atol=2e-6)
            np.savez(path, schema="velocity")
            with self.assertRaises(ValueError):
                GuideActor(path)


if __name__ == "__main__":
    unittest.main()
