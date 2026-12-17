"""Detect an ArUco marker and move the fingertips (tip frame) above its centre.

Position: the camera ray through the marker centre (crossing of the diagonals) intersected with
the marker plane from the scene model (aruco_<id> frame): no marker size / depth estimate needed,
so the height is always right. Markers not in the model fall back to solvePnP (--size).

With the wrist camera: first to --hover above the estimate, look again from close, then
straight down to --offset (default 2 cm) above the marker along world z, gripper pointing down.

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
parser.add_argument("--hover", type=float, default=0.15, help="wrist camera: tip height of the close look [m] (default: 0.15)")
parser.add_argument("--wrist-dx", type=float, default=0.0, help="wrist camera correction: added to the measured x [m]")
parser.add_argument("--wrist-dy", type=float, default=0.0, help="wrist camera correction: added to the measured y [m]")
parser.add_argument("--wrist-dz", type=float, default=0.0, help="wrist camera correction: added to the measured z [m]")
parser.add_argument("--frames", type=int, default=10, help="images to average the marker position over")
parser.add_argument("--timeout", type=float, default=10.0, help="seconds to look for the marker")
args = parser.parse_args()
# fixed correction of the wrist camera measurements (world, m), e.g. from its calibration error
correction = np.array([args.wrist_dx, args.wrist_dy, args.wrist_dz]) if args.camera == "camera_0" else np.zeros(3)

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

# marker plane from the scene model: point and normal
plane = None
for f in C.getFrames():
    if f.getAttributes().get("aruco_id") == args.id:
        R = f.getRotationMatrix()
        plane = (f.getPosition(), R[:, 2])
        print(f"marker {args.id}: plane of {f.name} (model position {np.round(f.getPosition(), 4)})")
if plane is None:
    print(f"marker {args.id} not in the scene model: solvePnP with size {args.size} m")


def intrinsics(shape):
    """K and distortion of the camera, scaled from the calibrated resolution to the image size."""
    a = cam.getAttributes()
    if "fxycxy" in a:  # the simulation renders with these too (without distortion)
        fx, fy, cx, cy = a["fxycxy"]
        dist = np.array(a.get("distortion", [0] * 5), float) if args.real else np.zeros(5)
    else:  # focalLength (in image heights), principal point at the centre
        fx = fy = a["focalLength"] * cam_h
        cx, cy = cam_w / 2, cam_h / 2
        dist = np.zeros(5)
    s = shape[1] / cam_w
    return np.array([[fx * s, 0, cx * s], [0, fy * s, cy * s], [0, 0, 1]]), dist


def diagonal_crossing(q):
    """Image of the marker centre: crossing of the diagonals TL-BR and TR-BL (exact under perspective)."""
    h = lambda p: np.array([p[0], p[1], 1.0])
    x = np.cross(np.cross(h(q[0]), h(q[2])), np.cross(h(q[1]), h(q[3])))
    return x[:2] / x[2]


def marker_position():
    """World position of the marker centre in the current image, None if not seen.

    getImage only (getImageDepthPcl opens its own RealSense thread: device busy on the real robot).
    """
    rgb = np.asarray(bot.getImage(args.camera), dtype=np.uint8)
    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    corners, ids, _ = detector.detectMarkers(bgr)
    cv2.aruco.drawDetectedMarkers(bgr, corners, ids)
    if ids is not None and args.id in ids.flatten():
        q = corners[list(ids.flatten()).index(args.id)].reshape(4, 2).astype(np.float64)
        cv2.drawMarker(bgr, tuple(int(v) for v in diagonal_crossing(q)), (0, 0, 255), cv2.MARKER_CROSS, 20, 2)
    cv2.imshow(args.camera, bgr)
    cv2.waitKey(1)
    if ids is None or args.id not in ids.flatten():
        return None
    K, dist = intrinsics(rgb.shape)
    T = cam.getTransform()  # camera pose now (C is synced: the wrist camera moves with the arm)
    ok, _, tvec = cv2.solvePnP(obj, q, K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    p_pnp = T[:3, :3] @ tvec.ravel() + T[:3, 3] + correction if ok else None
    if plane is None:
        return p_pnp, p_pnp
    c = cv2.undistortPoints(diagonal_crossing(q).reshape(1, 1, 2), K, dist).ravel()  # normalized image coords
    d = T[:3, :3] @ np.array([c[0], c[1], 1.0])  # ray direction (world)
    o = T[:3, 3]
    p0, n = plane
    t = (p0 - o) @ n / (d @ n)
    if t <= 0:
        return None
    return o + t * d + correction, p_pnp


def detect(label):
    """Median marker position over --frames images, None if not seen within --timeout."""
    samples, pnp = [], []
    t0 = time.time()
    while len(samples) < args.frames and time.time() - t0 < args.timeout:
        bot.sync(C, 0.1)
        r = marker_position()
        if r is not None:
            samples.append(r[0])
            if r[1] is not None:
                pnp.append(r[1])
    if not samples:
        print(f"{label}: marker {args.id} not found in {args.camera}")
        return None
    p = np.median(samples, axis=0)
    cam_pos = cam.getPosition()
    print(f"{label}: marker {args.id} at {np.round(p, 4)} ({len(samples)} images, "
          f"spread {np.round(np.ptp(samples, axis=0) * 1000, 1)} mm, {np.linalg.norm(p - cam_pos):.3f} m away)")
    if plane is not None and pnp:
        r = np.linalg.norm(np.median(pnp, axis=0) - cam_pos) / np.linalg.norm(p - cam_pos)
        print(f"  solvePnP distance / plane distance = {r:.3f}  (far from 1: wrong --size or intrinsics)")
    return p


def go_to(tip_pos, label, line_xy=None):
    """Move the fingertips to tip_pos, gripper pointing down; False if no path."""
    q = c4.ik_vertical(C, np.asarray(tip_pos) + [0, 0, c4.FINGER_PAD_Z], info=label, axis=None)
    path = c4.motion(C, q, vertical=(0.7, 1.0) if line_xy is None else (0.0, 1.0), line_xy=line_xy,
                     info=label, axis=None)
    if path is None:
        print(f"{label}: no collision-free path")
        return False
    c4.execute(bot, C, path)
    t0 = time.time()
    while time.time() - t0 < 1.0:  # let the controller settle (and the image catch up)
        bot.sync(C, 0.1)
    return True


# let the camera settle
t0 = time.time()
while time.time() - t0 < 2.0:
    bot.sync(C, 0.1)

c4.close_gripper(bot, C, None)  # fingers together: the tip is a point
marker = detect("first look")
if marker is None:
    del bot
    sys.exit(1)

if args.camera == "camera_0" and args.hover > args.offset:
    if go_to(marker + [0, 0, args.hover], "hover"):
        m = detect("close look")
        if m is not None:
            marker = m
            go_to(marker + [0, 0, args.hover], "re-centre")  # small move over the refined position

tip_target = marker + [0, 0, args.offset]
if go_to(tip_target, "down", line_xy=tip_target):
    tip = C.getFrame(c4.GRIPPER).getPosition() - [0, 0, c4.FINGER_PAD_Z]
    print(f"tip at {np.round(tip, 4)}, {np.round((tip - marker) * 1000, 1)} mm from the marker")

print("press q to go home")
bot.wait(C, forKeyPressed=True, forTimeToEnd=False)
bot.moveTo(q_home, timeCost=2.0)
bot.wait(C, forKeyPressed=False)
del bot
