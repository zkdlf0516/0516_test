import unittest

import cv2

from ar_robot_vision.core.config import CharucoConfig, PreprocessConfig
from ar_robot_vision.vision.charuco import detect_charuco_board, generate_charuco_board_image


class CharucoTests(unittest.TestCase):
    def test_generated_board_is_detectable(self):
        config = CharucoConfig()
        image = generate_charuco_board_image(config, pixels_x=700, pixels_y=900)
        image_bgr = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
        detection = detect_charuco_board(image_bgr, config, PreprocessConfig())
        self.assertIsNotNone(detection)
        self.assertGreaterEqual(detection.corner_count, 8)


if __name__ == "__main__":
    unittest.main()
