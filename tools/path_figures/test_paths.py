"""Offline regression tests. Run python -m unittest -v in this directory."""

import csv
import json
import tempfile
import unittest
from pathlib import Path
import numpy as np
from plot_paths import HERE, JOINTS, fk, load, panels, read, pose_indices


class PlotTest(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.tmp = Path(folder.name)
        self.sample = HERE / "case56046.json"

    def test_tip_and_sequence(self):
        np.testing.assert_allclose(
            fk(np.zeros((1, 6)))[0, -1, :3, 3], [0.000003739, -0.335500753, 1.00849877], atol=1e-7
        )
        case, obs, paths = load(self.sample, None)
        self.assertEqual((case, len(obs)), ("56046", 27))
        self.assertEqual([len(q) for q in paths.values()], [464, 441])
        sequence = panels({"nsg": fk(paths["nsg"])}, "sequence")
        self.assertEqual([v[1] for v in sequence], [0, 265, 440])

    def test_intermediate_poses(self):
        _, _, paths = load(self.sample, None)
        for q in paths.values():
            tcp = fk(q)[:, -1, :3, 3]
            s = np.r_[0, np.linalg.norm(np.diff(tcp, axis=0), axis=1).cumsum()]
            for count in (2, 3):
                indices = pose_indices(tcp, count)
                self.assertEqual(
                    indices,
                    [
                        int(np.argmin(abs(s - target)))
                        for target in np.linspace(0, s[-1], count + 2)
                    ],
                )
                self.assertTrue(np.all(np.diff(indices) > 0))
            self.assertEqual(pose_indices(tcp, 0), [0])
            with self.assertRaises(ValueError):
                pose_indices(tcp[:3], 2)
            with self.assertRaises(ValueError):
                pose_indices(np.zeros((5, 3)), 2)

    def test_invalid_pair(self):
        for key, value in (
            ("goal", [0] * 6),
            ("joint_order", list(reversed(JOINTS))),
            ("success", False),
            ("path", []),
            ("obstacles", [[9, 1, 1, 1, 1, 1, 1]]),
        ):
            with self.subTest(key=key):
                d = read(self.sample)
                d[key] = value
                f = self.tmp / "bad.json"
                f.write_text(json.dumps(d))
                with self.assertRaises(ValueError):
                    load(f, None)

    def test_wheeltec_e5_schema(self):
        _, _, paths = load(self.sample, None)
        src = read(self.sample)
        pair = dict(
            joint_names=JOINTS,
            pair_id="sample",
            start_rad=src["start"],
            goal_rad=src["goal"],
            frame="base_link",
            endpoint_tolerance_rad=0.001,
        )
        (self.tmp / "pair.json").write_text(json.dumps(pair))
        (self.tmp / "obstacles.json").write_text(json.dumps([0, 0, 0, -0.1, 1, 1, 0.2]))
        status = self.tmp / "planning_status.json"
        status.write_text(json.dumps({k: True for k in paths}))
        for key, path in paths.items():
            folder = self.tmp / key
            folder.mkdir()
            with (folder / "planned_waypoints.csv").open("w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["waypoint", "time_from_start_s", *[j + "_rad" for j in JOINTS]])
                w.writerows([i, 0, *row] for i, row in enumerate(path))
        _, obs, q = load(self.tmp, None)
        self.assertEqual(obs.shape, (1, 7))
        for key in paths:
            np.testing.assert_array_equal(paths[key], q[key])
        status.write_text('{"nsg":true,"rrt_connect":false}')
        with self.assertRaises(ValueError):
            load(self.tmp, None)
        self.assertEqual(list(load(self.tmp, "nsg")[2]), ["nsg"])
