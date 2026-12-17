"""Detect an ArUco marker and move the fingertips (tip frame) above it.

The marker position comes from solvePnP on the marker corners (known size --size, camera
intrinsics from the scene), median over several images. The fingertips go to
--offset (default 2 cm) above the marker centre along world z, gripper pointing down.

  python scripts/goto_aruco.py 12            # sim, wrist camera
  python scripts/goto_aruco.py 3 --real --camera camera_1
"""
import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import cv2
import numpy as np
import robotic as ry

from utils import board_params as bp
from utils import connect4_helper as c4
from utils.scene import load_scene

parser = argparse.ArgumentParser(description="Move the fingertips above the ArUco marker with the given id.")
parser.add_argument("id", type=int, help="ArUco marker id")
parser.add_argument("--camera", default="camera_0", help="camera frame (default: camera_0, the wrist camera)")
parser.add_argument("--real", action="store_true", help="use the real robot / cameras instead of the simulation")
parser.add_argument("--dict", default=bp.ARUCO_DICT, help=f"ArUco dictionary (default: {bp.ARUCO_DICT})")
parser.add_argument("--offset", type=float, default=0.02, help="tip height above the marker [m] (default: 0.02)")
parser.add_argument("--size", type=float, default=bp.ARUCO_SIZE, help=f"marker side [m] (default: {bp.ARUCO_SIZE})")
parser.add_argument("--frames", type=int, default=10, help="images to average the marker position over")
parser.add_argument("--timeout", type=float, default=10.0, help="seconds to look for the marker")
args = parser.parse_args()

C = load_scene(real=args.real)
q_home = C.getJointState()
bot = ry.BotOp(C, useRealRobot=args.real)

if args.real:
    realsense_frames = [f for f in C.getFrames() if "realsense" in f.getAttributes()]
    bot.launch_MultiRealSense(realsense_frames, captureColor=True, captureDepth=True)

detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, args.dict)),
                                   cv2.aruco.DetectorParameters())


cam = C.getFrame(args.camera)
cam_w, cam_h = cam.getAttributes().get("width", 848), cam.getAttributes().get("height", 480)
# the camera frames use the OpenCV axes (x right, y down, z forward): checked in the simulation
# the simulation renders the aruco_id quads with a white margin: the black square is ~3/4 of the quad
half = (args.size if args.real else 0.75 * args.size) / 2
obj = np.array([[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]])  # TL TR BR BL


def intrinsics(shape):
    """K and distortion of the camera, scaled from the calibrated resolution to the image size."""
    a = cam.getAttributes()
    if "fxycxy" in a and args.real:
        fx, fy, cx, cy = a["fxycxy"]
        dist = np.array(a.get("distortion", [0] * 5), float)
    else:  # simulation renders with focalLength (in image heights), principal point at the centre
        fx = fy = a["focalLength"] * cam_h
        cx, cy = cam_w / 2, cam_h / 2
        dist = np.zeros(5)
    s = shape[1] / cam_w
    return np.array([[fx * s, 0, cx * s], [0, fy * s, cy * s], [0, 0, 1]]), dist


def marker_position():
    """World position of the marker centre in the current image, None if not seen.

    getImage only (getImageDepthPcl opens its own RealSense thread: device busy on the real robot);
    the pose comes from solvePnP with the known marker size.
    """
    rgb = np.asarray(bot.getImage(args.camera), dtype=np.uint8)
    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    corners, ids, _ = detector.detectMarkers(bgr)
    cv2.aruco.drawDetectedMarkers(bgr, corners, ids)
    cv2.imshow(args.camera, bgr)
    cv2.waitKey(1)
    if ids is None or args.id not in ids.flatten():
        return None
    img_pts = corners[list(ids.flatten()).index(args.id)].reshape(4, 2).astype(np.float64)
    K, dist = intrinsics(rgb.shape)
    ok, _, tvec = cv2.solvePnP(obj, img_pts, K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    T = cam.getTransform()  # camera pose now (C is synced: the wrist camera moves with the arm)
    return T[:3, :3] @ (tvec.ravel()) + T[:3, 3]


# let the camera settle
t0 = time.time()
while time.time() - t0 < 2.0:
    bot.sync(C, 0.1)

samples = []
t0 = time.time()
while len(samples) < args.frames and time.time() - t0 < args.timeout:
    bot.sync(C, 0.1)
    p = marker_position()
    if p is not None:
        samples.append(p)
cv2.destroyAllWindows()

if not samples:
    print(f"marker {args.id} not found in {args.camera}")
    del bot
    sys.exit(1)

marker = np.median(samples, axis=0)
print(f"marker {args.id} at {np.round(marker, 4)} (world, {len(samples)} images, "
      f"spread {np.round(np.ptp(samples, axis=0) * 1000, 1)} mm)")

# tip frame = fingertips, FINGER_PAD_Z below the gripper frame
target = marker + [0, 0, args.offset + c4.FINGER_PAD_Z]

c4.close_gripper(bot, C, None)  # fingers together: the tip is a point
q = c4.ik_vertical(C, target, info="goto aruco", axis=None)
path = c4.motion(C, q, vertical=(0.7, 1.0), info="goto aruco", axis=None)
if path is None:
    print("no collision-free path to the marker")
else:
    c4.execute(bot, C, path)
    t0 = time.time()
    while time.time() - t0 < 1.0:  # let the controller settle before measuring
        bot.sync(C, 0.1)
    tip = C.getFrame(c4.GRIPPER).getPosition() - [0, 0, c4.FINGER_PAD_Z]
    print(f"tip at {np.round(tip, 4)}, {np.round((tip - marker) * 1000, 1)} mm from the marker")

print("press q to go home")
bot.wait(C, forKeyPressed=True, forTimeToEnd=False)
bot.moveTo(q_home, timeCost=2.0)
bot.wait(C, forKeyPressed=False)
del bot
