import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import cv2
import numpy as np
import robotic as ry

from utils.scene import load_scene

parser = argparse.ArgumentParser(description="Detect ArUco markers in a camera image.")
parser.add_argument("camera", nargs="?", default="camera_0", help="camera frame (default: camera_0, the wrist camera)")
parser.add_argument("--real", action="store_true", help="use the real robot / cameras instead of the simulation")
parser.add_argument("--dict", default="DICT_5X5_50", help="ArUco dictionary (default: DICT_5X5_50)")
args = parser.parse_args()

C = load_scene(real=args.real)
bot = ry.BotOp(C, useRealRobot=args.real)

if args.real:
    realsense_frames = [f for f in C.getFrames() if "realsense" in f.getAttributes()]
    bot.launch_MultiRealSense(realsense_frames, captureColor=True, captureDepth=True)

detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, args.dict)),
                                   cv2.aruco.DetectorParameters())

# let the camera settle before going
t0 = time.time()
while time.time() - t0 < 2.0:
    bot.sync(C, 0.1)

last_ids = None
while True:
    bot.sync(C, 0.1)
    rgb = np.asarray(bot.getImage(args.camera), dtype=np.uint8)
    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)

    corners, ids, _ = detector.detectMarkers(bgr)
    found = [] if ids is None else sorted(int(i) for i in ids.flatten())
    if found != last_ids:  # only when changes
        print(f"{len(found)} markers: {found}")
        last_ids = found

    cv2.aruco.drawDetectedMarkers(bgr, corners, ids)
    cv2.imshow(f"{args.camera} ({args.dict})", bgr)
    if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
        break

cv2.destroyAllWindows()
del bot
