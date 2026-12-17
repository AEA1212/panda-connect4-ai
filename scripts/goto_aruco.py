"""Detect an ArUco marker and move the fingertips (tip frame) above it.

The marker position comes from the camera's depth point cloud (median of the points inside
the marker), so no marker size / intrinsics are needed here. The fingertips go to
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


def marker_position():
    """World position of the marker centre in the current image, None if not seen (or no depth)."""
    rgb, _, pts = bot.getImageDepthPcl(args.camera, globalCoordinates=True)
    rgb, pts = np.asarray(rgb, dtype=np.uint8), np.asarray(pts)
    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    corners, ids, _ = detector.detectMarkers(bgr)
    cv2.aruco.drawDetectedMarkers(bgr, corners, ids)
    cv2.imshow(args.camera, bgr)
    cv2.waitKey(1)
    if ids is None or args.id not in ids.flatten():
        return None
    quad = corners[list(ids.flatten()).index(args.id)].reshape(4, 2)
    # shrink the polygon to its inner half: avoids depth bleeding at the marker edges
    quad = quad.mean(0) + 0.5 * (quad - quad.mean(0))
    mask = np.zeros(rgb.shape[:2], np.uint8)
    cv2.fillConvexPoly(mask, np.round(quad).astype(np.int32), 1)
    p = pts[mask.astype(bool)].reshape(-1, 3)
    p = p[np.isfinite(p).all(1) & (np.linalg.norm(p, axis=1) > 1e-6)]  # drop missing depth
    return np.median(p, axis=0) if len(p) else None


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
