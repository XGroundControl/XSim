"""Check timestamp joins independently of callback timing."""
import unittest
from types import SimpleNamespace

from rate_thrust_ros import IntegratedFeedback


def sample(n, rotating=True):
    return SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(to_nsec=lambda: n)),
        angular_velocity=SimpleNamespace(x=.2, y=-.1, z=.05 if rotating else 0.0))


class FeedbackTest(unittest.TestCase):
    def test_join_out_of_order_after_faster_imu(self):
        f = IntegratedFeedback()
        for key in ('odom', 'velocity', 'imu'):
            f.record(key, sample(42))
        f.record('pose', sample(41))
        f.record('imu', sample(43))
        self.assertIsNone(f.rotating_after(40))
        f.record('pose', sample(42))
        self.assertEqual([m.header.stamp.to_nsec() for m in f.rotating_after(40)], [42] * 4)
        self.assertIsNone(f.rotating_after(42))

    def test_must_rotate_and_be_complete(self):
        f = IntegratedFeedback()
        for key in f.keys:
            f.record(key, sample(1))
            f.record(key, sample(2, False))
            if key != 'velocity':
                f.record(key, sample(3))
        self.assertIsNone(f.rotating_after(1))
        f.record('velocity', sample(3))
        self.assertEqual(f.rotating_after(1)[0].header.stamp.to_nsec(), 3)

    def test_bounded_and_unrelated_topics_ignored(self):
        f = IntegratedFeedback()
        f.record('state', object())
        for i in range(1000):
            f.record('imu', sample(i))
        for key in ('pose', 'velocity', 'odom'):
            f.record(key, sample(1))
        self.assertIsNone(f.rotating_after(0))
        self.assertEqual(len(f.history['imu']), 64)


if __name__ == '__main__':
    unittest.main()
