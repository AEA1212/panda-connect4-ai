import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import cv2
import robotic as ry

from utils import board_params as bp
from utils.scene import load_scene
from vision import localization
from vision.camera import WRIST_CAMERA, get_image, start_cameras

parser = argparse.ArgumentParser(description="Detect ArUco markers in a camera image.")
parser.add_argument("camera", nargs="?", default=WRIST_CAMERA, help=f"camera frame (default: {WRIST_CAMERA}, the wrist camera)")
parser.add_argument("--real", action="store_true", help="use the real robot / cameras instead of the simulation")
parser.add_argument("--dict", default=bp.ARUCO_DICT, help=f"ArUco dictionary (default: {bp.ARUCO_DICT})")
args = parser.parse_args()

C = load_scene(real=args.real)
bot = ry.BotOp(C, useRealRobot=args.real)

if args.real:
    start_cameras(bot, C)

detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, args.dict)),
                                   cv2.aruco.DetectorParameters())

# let the camera settle before going
t0 = time.time()
while time.time() - t0 < 2.0:
    bot.sync(C, 0.1)

last_ids = None
while True:
    bot.sync(C, 0.1)
    rgb, _ = get_image(bot, C, args.camera, args.real)
    markers = localization.detect_markers(rgb, detector)
    found = sorted(markers)
    if found != last_ids:  # only when changes
        print(f"{len(found)} markers: {found}")
        last_ids = found

    if localization.show_markers(f"{args.camera} ({args.dict})", rgb, markers) in (ord("q"), 27):
        break

cv2.destroyAllWindows()
del bot
