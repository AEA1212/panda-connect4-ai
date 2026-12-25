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
from vision import localization as lz
from vision.camera import WRIST_CAMERA, get_image, start_cameras

parser = argparse.ArgumentParser(description="Move the fingertips above the ArUco marker with the given id.")
parser.add_argument("--id", type=int, default=26, help="ArUco marker id")
parser.add_argument("--camera", default=WRIST_CAMERA, help=f"camera frame (default: {WRIST_CAMERA}, the wrist camera)")
parser.add_argument("--real", action="store_true", help="use the real robot / cameras instead of the simulation")
parser.add_argument("--dict", default=bp.ARUCO_DICT, help=f"ArUco dictionary (default: {bp.ARUCO_DICT})")
parser.add_argument("--offset", type=float, default=0.02, help="tip height above the marker [m] (default: 0.02)")
parser.add_argument("--size", type=float, default=bp.ARUCO_SIZE, help=f"marker side [m] (default: {bp.ARUCO_SIZE})")
parser.add_argument("--hover", type=float, default=0.15,
                    help="wrist camera: tip height of the close look [m] (default: 0.15)")
parser.add_argument("--wrist-dx", type=float, default=0.0, help="wrist camera correction: added to the measured x [m]")
parser.add_argument("--wrist-dy", type=float, default=0.0, help="wrist camera correction: added to the measured y [m]")
parser.add_argument("--wrist-dz", type=float, default=0.0, help="wrist camera correction: added to the measured z [m]")
parser.add_argument("--frames", type=int, default=10, help="images to average the marker position over")
parser.add_argument("--timeout", type=float, default=10.0, help="seconds to look for the marker")
args = parser.parse_args()
# fixed correction of the wrist camera measurements (world, m), e.g. from its calibration error
correction = np.array([args.wrist_dx, args.wrist_dy, args.wrist_dz]) if args.camera == WRIST_CAMERA else np.zeros(3)

C = load_scene(real=args.real)
q_home = C.getJointState()
bot = ry.BotOp(C, useRealRobot=args.real)

if args.real:
    start_cameras(bot, C)

detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, args.dict)),
                                   cv2.aruco.DetectorParameters())
cam_frame = C.getFrame(args.camera)
size = args.size if args.real else lz.SIM_BLACK * args.size  # black square side, for solvePnP

# marker plane from the scene model
frame = lz.marker_frame(C, args.id)
if frame is None:
    print(f"marker {args.id} not in the scene model: solvePnP with size {args.size} m")
else:
    print(f"marker {args.id}: plane of {frame.name} (model position {np.round(frame.getPosition(), 4)})")


def marker_position():
    """World position of the marker centre in the current image and by solvePnP, None if not seen."""
    rgb, cam = get_image(bot, C, args.camera,
                         args.real)  # camera pose now (C is synced: the wrist camera moves with the arm)
    markers = lz.detect_markers(rgb, detector)
    q = markers.get(args.id)
    lz.show_markers(args.camera, rgb, markers, [] if q is None else [lz.marker_center(q)])
    if q is None:
        return None
    p_pnp = lz.pnp_position(cam, q, size)
    if p_pnp is not None:
        p_pnp = p_pnp + correction
    if frame is None:
        return None if p_pnp is None else (p_pnp, p_pnp)
    p = lz.marker_position(cam, q, frame)
    return None if p is None else (p + correction, p_pnp)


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
    cam_pos = cam_frame.getPosition()
    print(f"{label}: marker {args.id} at {np.round(p, 4)} ({len(samples)} images, "
          f"spread {np.round(np.ptp(samples, axis=0) * 1000, 1)} mm, {np.linalg.norm(p - cam_pos):.3f} m away)")
    if frame is not None and pnp:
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

if args.camera == WRIST_CAMERA and args.hover > args.offset:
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
