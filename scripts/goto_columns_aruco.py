import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import cv2
import numpy as np
import robotic as ry

from utils import board_params as bp
from utils import connect4_helper as c4
from utils.scene import load_scene
from vision import localization as lz
from vision.camera import start_cameras

parser = argparse.ArgumentParser(description="Localize the board from ArUco 0..3, then go to the columns.")
parser.add_argument("--real", action="store_true", help="use the real robot / cameras instead of the simulation")
parser.add_argument("--frames", type=int, default=10, help="images to take the median over")
args = parser.parse_args()

C = load_scene(real=args.real)
q_home = C.getJointState()

board = C.getFrame(bp.BOARD_FRAME)
bot = ry.BotOp(C, useRealRobot=args.real)

if args.real:
    start_cameras(bot, C)

bot.home(C)
c4.close_gripper(bot, C, None)

c4.settle(bot, C, 2.0)  # let the cameras settle


def localize(label):
    seen = lz.collect(bot, C, bp.BOARD_BASE_IDS, args.real, frames=args.frames)
    print(f"{label}: markers {sorted(seen)}")
    r = lz.localize_board(C, seen)
    if r is None:
        print(f"{label}: fewer than 2 of the markers 0..3 seen, board not moved")
        return False
    dx, dy, dyaw, rms = r
    print(f"{label}: board moved by dx {dx * 1000:+.1f} mm, dy {dy * 1000:+.1f} mm, yaw {np.degrees(dyaw):+.2f} deg "
          f"(fit residual {rms * 1000:.1f} mm) -> {np.round(board.getPosition(), 4)}")
    return True


ok = localize("first look")

if lz.look_above(bot, C, bp.BOARD_BASE_IDS):  # wrist camera above the base markers, looking down
    ok = localize("second look") or ok
else:
    print("second look: no collision-free path")
cv2.destroyAllWindows()

if not ok:
    print("board not localized: stop")
    bot.moveTo(q_home, timeCost=2.0)
    bot.wait(C, forKeyPressed=False)
    del bot
    sys.exit(1)

board_axis = C.getFrame(bp.BOARD_FRAME).getRotationMatrix()[:, 1]  # the fingers stay along it between columns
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
    paths = c4.goto_column(C, i, grasp_axis=board_axis)  # (up, over, down)
    if paths is None:
        print("  no collision-free path, skipped")
        continue
    for path in paths:
        c4.execute(bot, C, path)

bot.moveTo(q_home, timeCost=2.0)
bot.wait(C, forKeyPressed=False)
del bot
