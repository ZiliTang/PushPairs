import csv
import json
import unittest
from unittest.mock import patch
from collections import defaultdict
import benchmark as b
import gallery
import sim
import sorting


class BenchmarkTest(unittest.TestCase):
    def test_integrity_and_assignments(self):
        ids = set()
        scenes = set()
        for name, info in b.SUITES.items():
            rows = b.load_suite(name)
            self.assertEqual(len(rows), info["pairs"])
            for row in rows:
                self.assertNotIn(row["id"], ids)
                ids.add(row["id"])
                a, c = row["obs"]
                self.assertNotEqual(a, c)
                for o in (a, c):
                    self.assertFalse(sim.done(o))
                    for item in o["objects"]:
                        item.pop("goal")
                self.assertEqual(a, c)
                scenes.add(b.digest(a))
        self.assertEqual((len(ids), len(scenes)), (1596, 1436))

    def test_results(self):
        expected = {
            (name, row["id"], str(i))
            for name in b.SUITES
            for row in b.load_suite(name)
            for i in range(2)
        }
        seen = defaultdict(set)
        with open(b.ROOT / "results/reference.csv") as stream:
            for r in csv.DictReader(stream):
                key = (r["suite"], r["pair"], r["goal"])
                self.assertNotIn(key, seen[r["policy"]])
                self.assertIn(r["result"], ("success", "cpu", "horizon"))
                seen[r["policy"]].add(key)
        self.assertEqual(seen["astra"], expected)
        self.assertEqual(seen["blocked"], {k for k in expected if k[0] == "blocked"})

    def test_showcase_sources(self):
        cases = json.loads((b.ROOT / "results/examples.json").read_text())
        grid = [case for case in cases if "showcase" in case]
        self.assertEqual(len(grid), 24)
        self.assertEqual(len({case["id"] for case in grid}), 24)
        scenes = {
            row["id"]: row["obs"] for name in b.SUITES for row in b.load_suite(name)
        }
        with open(b.ROOT / "results/reference.csv") as stream:
            reference = {
                (r["pair"], int(r["goal"])): r
                for r in csv.DictReader(stream)
                if r["policy"] == "astra"
            }
        for case in grid:
            name = case["id"]
            self.assertIn(case["showcase"], (0, 1))
            self.assertEqual(len(case["items"]), 2)
            for goal, rec in enumerate(case["items"]):
                row = reference[name, goal]
                self.assertEqual(rec["initial"], scenes[name][goal])
                self.assertEqual(rec["final_sha256"], row["final_sha256"])
                self.assertEqual(rec["steps"], int(row["steps"]))
                self.assertEqual(rec["result"], row["result"])
            self.assertEqual(case["items"][case["showcase"]]["result"], "success")

    def test_demos_replay(self):
        for case in json.loads((b.ROOT / "results/examples.json").read_text()):
            for rec in case["items"]:
                self.assertEqual(len(gallery.replay(rec)["frames"]), rec["steps"] + 1)

    def test_deadline(self):
        o = sorting.make("shuffle3", 77, 0)

        class Slow:
            def act(self, obs):
                return 1.0, 0.0

        with patch.object(b.time, "process_time", side_effect=[0.0, 0.0, 0.0, 12.0]):
            row, moves = b.run_episode(Slow, o)
        self.assertEqual((row["result"], moves), ("cpu", []))

    def test_success_checks_speed_and_extent(self):
        o = sorting.make("reverse3", 77, 0)
        for body in o["objects"]:
            body["goal"] = dict(kind="circle", center=body["state"][:2], radius=1)
        self.assertTrue(sim.done(o))
        body["state"][5] = 0.21
        self.assertFalse(sim.done(o))
        body["state"][5] = 0.0
        body["goal"]["radius"] = 0.01
        self.assertFalse(sim.done(o))

    def test_control(self):
        o = sorting.make("shuffle3", 99, 0)
        w1, w2 = sim.World(o), sim.World(o)
        w1.step((2.0, 0.0))
        w2.step((1.0, 0.0))
        self.assertEqual(w1.obs(), w2.obs())
        with self.assertRaises(ValueError):
            w2.step((float("nan"), 0.0))


if __name__ == "__main__":
    unittest.main()
