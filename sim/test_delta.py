import math
import unittest

from delta import AZIMUTHS, BASELINE, BASELINE_Z, Delta, workspace


class DeltaTest(unittest.TestCase):
    def test_fk_inverts_ik_over_workspace(self):
        for p in workspace(BASELINE_Z):
            q = BASELINE.fk(BASELINE.ik(p), guess=(0, 0, BASELINE_Z))
            for a, b in zip(p, q):
                self.assertAlmostEqual(a, b, places=6)

    def test_leg_closes_over_workspace(self):
        for p in workspace(BASELINE_Z):
            for t, az in zip(BASELINE.ik(p), AZIMUTHS):
                self.assertAlmostEqual(BASELINE._residual(p, t, az), 0, places=9)

    def test_no_gap_is_a_textbook_delta(self):
        d, p = Delta(20, 40, 80), (7.0, 3.0, -78.0)
        for t, az in zip(d.ik(p), AZIMUTHS):
            self.assertAlmostEqual(math.dist(p, d.knee(t, az)), 80, places=9)

    def test_jacobian_matches_finite_difference(self):
        p, h = (6.0, -4.0, BASELINE_Z + 3), 1e-6
        ts, jac = BASELINE.ik(p), BASELINE.jacobian(p)
        for i in range(3):
            moved = [t + (h if i == j else 0) for j, t in enumerate(ts)]
            q = BASELINE.fk(moved, guess=p)
            for axis in range(3):
                self.assertAlmostEqual((q[axis] - p[axis]) / h, jac[i][axis], places=3)

    def test_centre_is_symmetric_and_far_points_unreachable(self):
        a, b, c = BASELINE.ik((0, 0, BASELINE_Z))
        self.assertAlmostEqual(a, b)
        self.assertAlmostEqual(b, c)
        self.assertIsNone(Delta(20, 40, 80).ik((0, 0, -200)))


if __name__ == "__main__":
    unittest.main()
