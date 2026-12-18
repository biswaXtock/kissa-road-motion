import math
import unittest
from roadstep import Road, Waypoint, sample_walk, route_inside_mask

class MotionTests(unittest.TestCase):
    def setUp(self):
        self.road = Road([Waypoint(115, 565, 1), Waypoint(320, 520, .87),
                          Waypoint(440, 425, .65), Waypoint(590, 405, .57),
                          Waypoint(735, 320, .37)])
        self.frames = [sample_walk(self.road, i / 24, 7) for i in range(169)]

    def test_endpoints(self):
        self.assertAlmostEqual(self.frames[0]["root_x"], 115)
        self.assertAlmostEqual(self.frames[0]["root_y"], 565)
        self.assertAlmostEqual(self.frames[-1]["root_x"], 735)
        self.assertAlmostEqual(self.frames[-1]["root_y"], 320)

    def test_perspective(self):
        self.assertAlmostEqual(self.frames[0]["scale"], 1)
        self.assertAlmostEqual(self.frames[-1]["scale"], .37)
        self.assertTrue(all(a["scale"] >= b["scale"] for a, b in zip(self.frames, self.frames[1:])))

    def test_planted_feet_are_stationary(self):
        checked = 0
        for a, b in zip(self.frames, self.frames[1:]):
            for name in ("left_foot", "right_foot"):
                u, v = a[name], b[name]
                if u["planted"] and v["planted"] and u["contact_s"] == v["contact_s"]:
                    self.assertLess(math.hypot(u["x"]-v["x"], u["y"]-v["y"]), 1e-7)
                    checked += 1
        self.assertGreater(checked, 30)

    def test_alternation_and_no_flight(self):
        self.assertTrue(all(f["left_foot"]["planted"] or f["right_foot"]["planted"] for f in self.frames))
        for name in ("left_foot", "right_foot"):
            self.assertTrue(any(f[name]["planted"] for f in self.frames))
            self.assertTrue(any(not f[name]["planted"] for f in self.frames))

    def test_route_mask(self):
        self.assertTrue(route_inside_mask(self.road, lambda x,y: 90<=x<=760 and 300<=y<=590))
        self.assertFalse(route_inside_mask(self.road, lambda x,y: y>=480))

    def test_facing(self):
        self.assertGreaterEqual(len({f["view"] for f in self.frames}), 2)

    def test_input_validation(self):
        with self.assertRaises(ValueError):
            Road([Waypoint(2, 2, 1), Waypoint(2, 2, 1)])
        with self.assertRaises(ValueError):
            Road([Waypoint(2, 2, 1), Waypoint(3, 3, math.nan)])
        with self.assertRaises(ValueError):
            sample_walk(self.road, 1, 0)
        with self.assertRaises(ValueError):
            sample_walk(self.road, 1, 7, step_length=0)

if __name__ == "__main__":
    unittest.main()
