import unittest
from Final.controller import Controller


class PriorityTests(unittest.TestCase):
    def setUp(self):
        self.c = Controller()
        self.c.clock = self
        self.t = 0
        self.c.reset()

    def now(self):
        return self.t

    def report(self, t, phase="B", detected=False, crossing=False):
        self.t = t
        self.c.police_report({"phase": phase, "crossing": crossing}, detected)
        self.c.update()
        return self.c.state()["state"]

    def test_confirmation_and_clearance(self):
        self.c.queue["A"] = 10
        self.assertEqual(self.report(5), "A_GREEN")
        self.assertIsNone(self.c.priority)
        self.assertEqual(self.report(6, detected=True), "A_GREEN")
        self.assertEqual(self.report(7), "A_YELLOW")
        self.assertEqual(self.report(9), "A_YELLOW")
        self.assertEqual(self.report(10), "A_ALL_RED")
        self.assertEqual(self.report(11), "A_ALL_RED")
        self.assertEqual(self.report(12, crossing=True), "A_ALL_RED")
        self.assertEqual(self.report(13), "B_GREEN")
        self.assertEqual(self.c.signal("A"), "red")

    def test_hold_release_and_timeout(self):
        for t in range(50):
            self.assertEqual(self.report(t, "A", t == 0), "A_GREEN")
        self.c.police_report(None, False)
        self.c.update()
        self.assertEqual(self.c.stage, "YELLOW")
        self.c.reset()
        self.report(50, "A", True)
        self.t = 53
        self.c.update()
        self.assertIsNone(self.c.priority)

    def test_request_during_yellow(self):
        self.t = 20
        self.c.update()
        self.assertEqual(self.report(21, "A", True), "A_YELLOW")
        self.assertEqual(self.report(23, "A"), "A_ALL_RED")
        self.assertEqual(self.report(25, "A"), "A_GREEN")
        self.c.reset()
        self.assertIsNone(self.c.priority)


if __name__ == "__main__":
    unittest.main()
