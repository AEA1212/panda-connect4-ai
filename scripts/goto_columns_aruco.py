"""Localize the board from its base ArUco markers 0..3 (at least 2), then go to the columns.

1. detect markers 0..3 with the cameras (default: wrist + both side cameras), median over images
2. fit the board's x, y and turn about z to them (its height from the model), move the board frame
3. with the wrist camera: look again from above the board and fit again (markers bigger, closer)
4. like goto_columns.py: enter / space -> next column, q -> home

  python scripts/goto_columns_aruco.py
  python scripts/goto_columns_aruco.py --real
  python scripts/goto_columns_aruco.py --sim-offset 0.03 -0.02 5   # sim: shift the real board to test
"""
import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import cv2
import numpy as np
import robotic as ry

from utils import aruco_helper as ah
from utils import board_params as bp
from utils import connect4_helper as c4
from utils.scene import load_scene

parser = argparse.ArgumentParser(description="Localize the board from ArUco 0..3, then go to the columns.")
parser.add_argument("--real", action="store_true", help="use the real robot / cameras instead of the simulation")
parser.add_argument("--cameras", nargs="+", default=["camera_0", "camera_1", "camera_2"], help="cameras to detect with")
parser.add_argument("--look-height", type=float, default=0.40,
                    help="wrist camera: tip height above the board markers for the second look [m], 0 = no second look")
parser.add_argument("--wrist-dx", type=float, default=0.0, help="wrist camera correction: added to the measured x [m]")
parser.add_argument("--wrist-dy", type=float, default=0.0, help="wrist camera correction: added to the measured y [m]")
parser.add_argument("--wrist-dz", type=float, default=0.0, help="wrist camera correction: added to the measured z [m]")
parser.add_argument("--frames", type=int, default=10, help="images per camera to take the median over")
parser.add_argument("--sim-offset", type=float, nargs=3, metavar=("DX", "DY", "DYAW_DEG"),
                    help="simulation only: move the simulated board by this, the model keeps the old pose")
args = parser.parse_args()

C = load_scene(real=args.real)
q_home = C.getJointState()

board = C.getFrame(bp.BOARD_FRAME)
T_model = board.getTransform()
if args.sim_offset and not args.real:
    dx, dy, dyaw = args.sim_offset[0], args.sim_offset[1], np.radians(args.sim_offset[2])
    D = np.eye(4)
    D[:2, :2] = [[np.cos(dyaw), -np.sin(dyaw)], [np.sin(dyaw), np.cos(dyaw)]]
    D[:2, 3] = [dx, dy]
    T = D @ T_model
    board.setPosition(T[:3, 3])
    board.setQuaternion(ah._quat(T[:3, :3]))

bot = ry.BotOp(C, useRealRobot=args.real)  # the simulation copies C here (with the shifted board)

if args.sim_offset and not args.real:  # back to the nominal model: vision has to find the shift
    board.setPosition(T_model[:3, 3])
    board.setQuaternion(ah._quat(T_model[:3, :3]))

if args.real:
    realsense_frames = [f for f in C.getFrames() if "realsense" in f.getAttributes()]
    bot.launch_MultiRealSense(realsense_frames, captureColor=True, captureDepth=True)

bot.home(C)
c4.close_gripper(bot, C, None)

# let the cameras settle
t0 = time.time()
while time.time() - t0 < 2.0:
    bot.sync(C, 0.1)


def localize(cameras, label):
    seen = ah.collect(bot, C, cameras, bp.BOARD_BASE_IDS, args.real, frames=args.frames,
                      wrist_offset=[args.wrist_dx, args.wrist_dy, args.wrist_dz])
    print(f"{label}: markers {sorted(seen)} ({', '.join(cameras)})")
    r = ah.localize_board(C, seen)
    if r is None:
        print(f"{label}: fewer than 2 of the markers 0..3 seen, board not moved")
        return False
    dx, dy, dyaw, rms = r
    print(f"{label}: board moved by dx {dx * 1000:+.1f} mm, dy {dy * 1000:+.1f} mm, yaw {np.degrees(dyaw):+.2f} deg "
          f"(fit residual {rms * 1000:.1f} mm) -> {np.round(board.getPosition(), 4)}")
    return True


ok = localize(args.cameras, "first look")

if "camera_0" in args.cameras and args.look_height > 0:
    # wrist camera above the middle of the base markers, looking down
    centre = np.mean([ah.marker_frames(C)[i].getPosition() for i in bp.BOARD_BASE_IDS], axis=0)
    q = c4.ik_vertical(C, centre + [0, 0, args.look_height + c4.FINGER_PAD_Z], info="look", axis=None)
    path = c4.motion(C, q, vertical=(0.7, 1.0), info="look", axis=None)
    if path is None:
        print("second look: no collision-free path")
    else:
        c4.execute(bot, C, path)
        t0 = time.time()
        while time.time() - t0 < 1.0:  # let the arm settle and the image catch up
            bot.sync(C, 0.1)
        ok = localize(["camera_0"], "second look") or ok
cv2.destroyAllWindows()

if not ok:
    print("board not localized: stop")
    bot.moveTo(q_home, timeCost=2.0)
    bot.wait(C, forKeyPressed=False)
    del bot
    sys.exit(1)

if args.sim_offset and not args.real:
    print(f"sim truth: shift {args.sim_offset[0] * 1000:+.1f} mm, {args.sim_offset[1] * 1000:+.1f} mm, "
          f"yaw {args.sim_offset[2]:+.2f} deg")

print("enter / space: next column, q: home")
for i in range(bp.COLS):
    while True:
        bot.sync(C, 0.1)
        key = bot.getKeyPressed()
        if key == 13 or key == ord(' '):
            break
        if key == ord('q'):
            bot.moveTo(q_home, timeCost=2.0)
            bot.wait(C, forKeyPressed=False)
            del bot
            sys.exit(0)

    print(f"column {i}")
    paths = c4.goto_column(C, i)  # (up, over, down)
    if paths is None:
        print("  no collision-free path, skipped")
        continue
    for path in paths:
        c4.execute(bot, C, path)

bot.moveTo(q_home, timeCost=2.0)
bot.wait(C, forKeyPressed=False)
del bot
