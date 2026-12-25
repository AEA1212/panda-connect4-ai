from dataclasses import dataclass

import cv2
import numpy as np

WRIST_CAMERA = "camera_0"
SIDE_CAMERAS = ("camera_1", "camera_2")  # third-person cameras on the table (left, right)
CAMERAS = (WRIST_CAMERA, *SIDE_CAMERAS)


@dataclass
class Camera:
    # The camera frames use the OpenCV axes (x right, y down, z forward).
    K: np.ndarray  # 3x3 intrinsics
    dist: np.ndarray  # distortion (k1, k2, p1, p2, k3)
    T: np.ndarray  # 4x4 camera pose in the world (OpenCV axes)

    @classmethod
    def from_config(cls, C, name, real=False, shape=None):
        """Camera from the frame name of C: intrinsics from its attributes, pose at the current state.
        """
        frame = C.getFrame(name)
        attributes = frame.getAttributes()

        fx, fy, cx, cy = attributes["fxycxy"]
        dist = np.array(attributes.get("distortion", [0] * 5), float) if real else np.zeros(5)

        w, h = attributes.get("width", 848), attributes.get("height", 480)
        s = 1.0 if shape is None else shape[1] / w
        K = np.array([[fx * s, 0, cx * s], [0, fy * s, cy * s], [0, 0, 1]])
        return cls(K, dist, np.asarray(frame.getTransform(), float))

    @property
    def position(self):
        return self.T[:3, 3]

    def project(self, points):
        """Pixels (N x 2) of world points (N x 3)."""
        T_inv = np.linalg.inv(self.T)
        rvec, _ = cv2.Rodrigues(T_inv[:3, :3])
        px, _ = cv2.projectPoints(np.asarray(points, float).reshape(-1, 1, 3), rvec, T_inv[:3, 3], self.K, self.dist)
        return px.reshape(-1, 2)

    def ray(self, px):
        """World ray (origin, direction) through pixel px; direction scaled to depth 1."""
        n = cv2.undistortPoints(np.asarray(px, float).reshape(1, 1, 2), self.K, self.dist).ravel()
        return self.position.copy(), self.T[:3, :3] @ np.array([n[0], n[1], 1.0])

    def to_plane(self, px, p0, normal):
        """World point of pixel px on the plane through p0 with normal; None if parallel or behind the camera."""
        o, d = self.ray(px)
        dn = d @ normal
        if abs(dn) < 1e-6:
            return None
        t = (np.asarray(p0) - o) @ normal / dn
        return o + t * d if t > 0 else None


def start_cameras(bot, C):
    """Real robot: start the RealSense cameras of C (its frames with a realsense attribute)."""
    frames = [f for f in C.getFrames() if "realsense" in f.getAttributes()]
    bot.launch_MultiRealSense(frames, captureColor=True, captureDepth=True)


def get_image(bot, C, name, real=False):
    """RGB image of camera name and its Camera at the current robot state (C must be synced)."""
    rgb = np.asarray(bot.getImage(name), dtype=np.uint8)
    return rgb, Camera.from_config(C, name, real, rgb.shape)
