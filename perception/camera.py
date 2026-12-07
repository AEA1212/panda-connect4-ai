from dataclasses import dataclass

import numpy as np

WRIST_CAMERA = "camera_0"
SIDE_CAMERAS = ("camera_1", "camera_2")  # third-person cameras on the table (left, right)


@dataclass
class Camera:
    K: np.ndarray  # 3x3 intrinsics
    dist: np.ndarray  # distortion (k1, k2, p1, p2, k3)
    T: np.ndarray  # 4x4 camera pose in the world (OpenCV axes)

    @classmethod
    def from_config(cls, C, name):
        """Camera from the frame name of C (attributes fxycxy, distortion; calibrated pose)."""
        raise NotImplementedError

    def project(self, points):
        """Pixels (N x 2) of world points (N x 3)."""
        raise NotImplementedError


def get_image(bot, C, name):
    """RGB image of camera name and its Camera at the current robot state."""
    raise NotImplementedError
