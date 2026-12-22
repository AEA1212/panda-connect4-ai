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
from vision.camera import start_cameras

parser = argparse.ArgumentParser(description="Localize holder and board by ArUco, then drop one disc.")
parser.add_argument("color", nargs="?", default="black", choices=list(bp.HOLDER_ARUCO), help="holder (default: black)")
parser.add_argument("k", nargs="?", type=int, default=0, choices=range(bp.N_DISCS), metavar="k",
                    help=f"disc in the holder, 0..{bp.N_DISCS - 1} (default: 0)")
parser.add_argument("col", nargs="?", type=int, default=3, choices=range(bp.COLS), metavar="col",
                    help=f"column, 0..{bp.COLS - 1} (default: 3)")
parser.add_argument("--real", action="store_true", help="use the real robot / cameras instead of the simulation")
parser.add_argument("--look-height", type=float, default=0.40,
                    help="wrist camera: tip height above the markers for the close looks [m], 0 = none")
parser.add_argument("--wrist-dx", type=float, default=0.0, help="wrist camera correction: added to the measured x [m]")
parser.add_argument("--wrist-dy", type=float, default=0.0, help="wrist camera correction: added to the measured y [m]")
parser.add_argument("--wrist-dz", type=float, default=0.0, help="wrist camera correction: added to the measured z [m]")
parser.add_argument("--frames", type=int, default=10, help="images to take the median over")
parser.add_argument("--sim-board", type=float, nargs=3, metavar=("DX", "DY", "DYAW_DEG"),
                    help="simulation only: move the simulated board, the model keeps the old pose")
parser.add_argument("--sim-holder", type=float, nargs=3, metavar=("DX", "DY", "DYAW_DEG"),
                    help="simulation only: move the simulated holder (and its discs), the model keeps the old pose")
args = parser.parse_args()

disc = f"disc_{args.color}_{args.k}"
board_ids = list(bp.BOARD_BASE_IDS)
holder_ids = list(bp.HOLDER_ARUCO[args.color])
wrist_offset = [args.wrist_dx, args.wrist_dy, args.wrist_dz]

C = load_scene(real=args.real)
q_home = C.getJointState()
disc_rel = lz.disc_offsets(C, args.color)  # discs in the holder, nominal

# simulation test: the simulated world gets the shifted poses, the model keeps the nominal ones
sim_moves = []
if not args.real:
    if args.sim_board:
        sim_moves.append(([bp.BOARD_FRAME], args.sim_board))
    if args.sim_holder:
        sim_moves.append((lz.holder_frames(C, args.color), args.sim_holder))
nominal = {n: C.getFrame(n).getTransform() for frames, _ in sim_moves for n in frames}
for frames, (dx, dy, dyaw) in sim_moves:
    lz.apply_transform(C, frames, lz.planar_transform(dx, dy, np.radians(dyaw)))

bot = ry.BotOp(C, useRealRobot=args.real)  # the simulation copies C here

for n, T in nominal.items():  # back to the nominal model: vision has to find the shifts
    lz.set_transform(C, n, T)

if args.real:
    start_cameras(bot, C)

bot.home(C)
c4.close_gripper(bot, C, None)  # fingers together while moving around to look

t0 = time.time()
while time.time() - t0 < 2.0:  # let the cameras settle
    bot.sync(C, 0.1)


def fit(seen, what, label):
    """Fit the board or the holder to the markers seen; True if done."""
    if what == "board":
        r = lz.localize_board(C, seen)
        frame, ids = bp.BOARD_FRAME, board_ids
    else:
        r = lz.localize_holder(C, args.color, seen)
        if r is not None:
            lz.snap_discs(C, args.color, disc_rel, bot=None if args.real else bot)
        frame, ids = bp.HOLDER_FRAMES[args.color], holder_ids
    print(f"{label} {what}: markers {sorted(i for i in seen if i in ids)}")
    if r is None:
        print(f"  fewer than 2 markers seen, {what} not moved")
        return False
    dx, dy, dyaw, rms = r
    print(f"  moved by dx {dx * 1000:+.1f} mm, dy {dy * 1000:+.1f} mm, yaw {np.degrees(dyaw):+.2f} deg "
          f"(fit residual {rms * 1000:.1f} mm) -> {np.round(C.getFrame(frame).getPosition(), 4)}")
    return True


def look_above(ids, label):
    """Wrist camera above the middle of the markers ids, looking down; False if no path."""
    centre = np.mean([lz.marker_frames(C)[i].getPosition() for i in ids], axis=0)
    q = c4.ik_vertical(C, centre + [0, 0, args.look_height + c4.FINGER_PAD_Z], info=label, axis=None)
    path = c4.motion(C, q, vertical=(0.7, 1.0), info=label, axis=None)
    if path is None:
        print(f"{label}: no collision-free path")
        return False
    c4.execute(bot, C, path)
    t0 = time.time()
    while time.time() - t0 < 1.0:  # let the arm settle and the image catch up
        bot.sync(C, 0.1)
    return True


def stop(msg):
    print(msg)
    bot.moveTo(q_home, timeCost=2.0)
    bot.wait(C, forKeyPressed=False)
    sys.exit(1)


# 1. first look from home
seen = lz.collect(bot, C, board_ids + holder_ids, args.real, frames=args.frames, offset=wrist_offset)
ok = {"holder": fit(seen, "holder", "first look"), "board": fit(seen, "board", "first look")}

# 2. close looks
if args.look_height > 0:
    for what, ids in (("holder", holder_ids), ("board", board_ids)):
        if look_above(ids, f"close look {what}"):
            seen = lz.collect(bot, C, ids, args.real, frames=args.frames, offset=wrist_offset)
            ok[what] = fit(seen, what, "close look") or ok[what]
cv2.destroyAllWindows()

for what in ok:
    if not ok[what]:
        stop(f"{what} not localized: stop")
for frames, (dx, dy, dyaw) in sim_moves:
    print(f"sim truth {frames[0]}: shift {dx * 1000:+.1f} mm, {dy * 1000:+.1f} mm, yaw {dyaw:+.2f} deg")

# 3. grasp and drop, as drop_disc.py (from home: the planner starts badly from the look poses)
bot.moveTo(q_home, timeCost=2.0)
bot.wait(C, forKeyPressed=False, forTimeToEnd=True)
c4.open_gripper(bot, C)
axis = bp.holder_axis(C, args.color)  # the fingers close along the holder (= the disc axis)
grasp = c4.grasp_disc(C, bp.holder_slot(C, args.color, args.k), axis=axis)
if grasp is None:
    stop(f"no collision-free grasp for {disc}")
for path in grasp:
    c4.execute(bot, C, path)
c4.close_gripper(bot, C, disc)

to_column = c4.goto_column(C, args.col, disc, grasp_axis=axis)
if to_column is None:
    stop(f"no collision-free path to column {args.col}")
for path in to_column:
    c4.execute(bot, C, path)

c4.open_gripper(bot, C, disc)
print(f"{disc} dropped into column {args.col}")

bot.moveTo(q_home, timeCost=2.0)
bot.wait(C, forKeyPressed=False)
del bot
