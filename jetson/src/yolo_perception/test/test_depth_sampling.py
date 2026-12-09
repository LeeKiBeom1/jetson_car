import unittest

import numpy as np

from yolo_perception.yolo_node import sample_depth_m


class TestDepthSampling(unittest.TestCase):
    def test_16uc1_depth_is_converted_from_millimeters(self) -> None:
        image = np.array(
            [[0, 1000, 3000], [0, 0, 0], [0, 0, 0]], dtype=np.uint16
        )

        self.assertEqual(sample_depth_m(image, "16UC1", 1, 0), 2.0)

    def test_32fc1_ignores_invalid_depth_values(self) -> None:
        image = np.array([[0.0, 1.0, np.nan], [2.0, np.inf, 0.0]], dtype=np.float32)

        self.assertEqual(sample_depth_m(image, "32FC1", 1, 0), 1.5)

    def test_returns_none_when_no_valid_depth_is_in_the_region(self) -> None:
        image = np.zeros((5, 5), dtype=np.uint16)

        self.assertIsNone(sample_depth_m(image, "16UC1", 2, 2))

    def test_rejects_unsupported_encoding(self) -> None:
        image = np.ones((5, 5), dtype=np.uint8)

        with self.assertRaises(ValueError):
            sample_depth_m(image, "mono8", 2, 2)


if __name__ == "__main__":
    unittest.main()
