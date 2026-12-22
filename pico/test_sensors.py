import unittest
from Final.controller import Controller


class SensorTests(unittest.TestCase):
    def setUp(self):
        self.c = Controller()
        self.c.clock = self
        self.t = 0
        self.c.reset()

    def now(self):
        return self.t

    def sample(self, t, entered, left, people=0):
        self.t = t
        return self.c.sync({"sensors": {
            "E": {"radar": [[i, -50 if i < left else 20 + 520*i, 200, 5]
                            for i in range(entered)], "tof": [3000]*6},
            "N": {"radar": [], "tof": [1400]*people + [3000]*(6-people)}
        }, "events": [{"type": "arrive", "phase": "B"}]})

    def test_counts(self):
        self.assertEqual(self.sample(0, 2, 0, 2)["queue"]["B"], 0)
        self.assertEqual(self.sample(0.4, 2, 0, 2)["p_c"], 0)
        s = self.sample(0.6, 2, 0, 2)
        self.assertEqual(s["p_c"], 2)
        self.assertTrue(s["ped_request"]["A"])
        self.assertEqual(s["queue"]["B"], 2)
        self.assertEqual(s["t_sw"], 20 - 2*1.5 - 2*0.5)
        self.sample(1.1, 2, 0)
        self.sample(1.6, 2, 0)
        self.assertEqual(self.sample(2.1, 2, 0)["queue"]["B"], 2)
        for i in range(3):
            self.assertEqual(self.sample(2.5, 2, 1)["queue"]["B"], 1)
        self.assertEqual(len(self.c.departures["B"]), 1)
        self.assertEqual(self.sample(3, 2, 2)["queue"]["B"], 0)
        self.assertEqual(self.sample(3, 2, 2)["p_c"], 0)
        self.assertEqual(self.c.state()["radar_passed"]["E"], 2)

    def test_lane_filter_motion_jitter_and_loss(self):
        for self.t in (0, 0.4, 0.8):
            self.c.read_sensors({"E": {"radar": [[1, 50, -200, 0], [2, 500, 200, 900],
                [3, -5 if self.t else 8, 200, 0]], "tof": [3000]*6}})
        self.assertEqual(self.c.queue["B"], 1)
        self.assertEqual(self.c.state()["radar_passed"]["E"], 0)
        self.assertEqual(self.sample(1.2, 0, 0)["queue"]["B"], 1)
        self.assertEqual(self.sample(1.7, 0, 0)["queue"]["B"], 0)

    def test_dropout(self):
        self.sample(0, 1, 0, 1)
        self.sample(2, 1, 0, 1)
        self.t = 6
        self.c.update()
        self.assertFalse(self.c.state()["sensors_online"])
        self.assertEqual(self.c.queue["B"], 0)
        self.assertEqual(self.c.ped_count["A"], 0)

if __name__ == "__main__":
    unittest.main()
