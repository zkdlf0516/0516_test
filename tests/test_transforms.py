import unittest

import numpy as np

from ar_robot_vision.core.transforms import (
    euler_zyx_rx_ry_rz_to_rotation_matrix,
    invert_transform,
    make_transform,
    rotation_matrix_to_euler_zyx_rx_ry_rz,
)


class TransformTests(unittest.TestCase):
    def test_invert_transform(self):
        transform = make_transform(
            euler_zyx_rx_ry_rz_to_rotation_matrix(1.0, 2.0, 3.0),
            np.array([0.1, -0.2, 0.3]),
        )
        identity = transform @ invert_transform(transform)
        np.testing.assert_allclose(identity, np.eye(4), atol=1e-9)

    def test_euler_zyx_roundtrip(self):
        expected = (1.25, -2.5, 3.75)
        rotation = euler_zyx_rx_ry_rz_to_rotation_matrix(*expected)
        actual = rotation_matrix_to_euler_zyx_rx_ry_rz(rotation)
        np.testing.assert_allclose(actual, expected, atol=1e-9)


if __name__ == "__main__":
    unittest.main()
