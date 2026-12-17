import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import robotic as ry

from utils import board_params as bp
from utils import connect4_helper as c4
from utils.scene import load_scene

parser = argparse.ArgumentParser(description="Take one disc from a holder and drop it into a column.")
parser.add_argument("color", nargs="?", default="black", choices=list(bp.HOLDER_ARUCO), help="holder (default: black)")
parser.add_argument("k", nargs="?", type=int, default=0, choices=range(bp.N_DISCS), metavar="k",
                    help=f"disc in the holder, 0..{bp.N_DISCS - 1} (default: 0)")
parser.add_argument("col", nargs="?", type=int, default=3, choices=range(bp.COLS), metavar="col",
                    help=f"column, 0..{bp.COLS - 1} (default: 3)")
parser.add_argument("--real", action="store_true", help="run on the real robot instead of the simulation")
args = parser.parse_args()

disc = f"disc_{args.color}_{args.k}"

C = load_scene(real=args.real)
q_home = C.getJointState()

bot = ry.BotOp(C, useRealRobot=args.real)
bot.home(C)

# Open the gripper
c4.open_gripper(bot, C)

# Plan the grasp 2 motions (to_above, down)
axis = bp.holder_axis(C, args.color)   # the fingers close along the holder (= the disc axis)
grasp = c4.grasp_disc(C, bp.holder_slot(C, args.color, args.k), axis=axis)

# Execute the grasp motion
if grasp is None:
    sys.exit(f"no collision-free grasp for {disc}")
for path in grasp:
    c4.execute(bot, C, path)
c4.close_gripper(bot, C, disc)

# Plan the to_column 3 motions (up, over, down)
to_column = c4.goto_column(C, args.col, disc, grasp_axis=axis)

# Execute the to_column motion
if to_column is None:
    sys.exit(f"no collision-free path to column {args.col}")
for path in to_column:
    c4.execute(bot, C, path)

# Open the gripper
c4.open_gripper(bot, C, disc)
print(f"{disc} dropped into column {args.col}")

bot.moveTo(q_home, timeCost=2.0)
bot.wait(C, forKeyPressed=False)
del bot
