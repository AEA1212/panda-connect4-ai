import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import cv2
import numpy as np
import robotic as ry

import config as cfg
from solver.position_array import Position
from robot import connect4_helper as c4
from robot.scene import load_scene
from robot.sim import set_board
from vision import board_reader
from vision import localization
from vision import masking
from vision.camera import WRIST_CAMERA, start_cameras

parser = argparse.ArgumentParser(description="Crop board (side camera) and holder (wrist camera), show the patches.")
parser.add_argument("--real", action="store_true", help="use the real robot / cameras instead of the simulation")
parser.add_argument("--color", default="black", choices=list(cfg.HOLDER_ARUCO), help="holder (default: black)")
parser.add_argument("--state", help="simulation: board to start with.")
args = parser.parse_args()

state = None
if args.state:
    if args.real:
        parser.error("--state only in the simulation")
    rows = args.state.split("/")  # bottom first
    if len(rows) > cfg.ROWS or any(len(r) != cfg.COLS or set(r) - set("012") for r in rows):
        parser.error(f"--state: up to {cfg.ROWS} rows of {cfg.COLS} digits 0, 1, 2, joined by /")
    rows += ["0" * cfg.COLS] * (cfg.ROWS - len(rows))
    state = np.array([[int(ch) for ch in row] for row in rows])  # row 0 = bottom
    if (np.diff((state > 0).astype(int), axis=0) > 0).any() or (state == 1).sum() > cfg.N_DISCS:
        parser.error(f"--state: a disc above an empty cell, or more than {cfg.N_DISCS} black discs")

C = load_scene(real=args.real)
q_home = C.getJointState()
if state is not None:
    set_board(C, state, args.color)  # black discs from the holder, orange ones added
bot = ry.BotOp(C, useRealRobot=args.real)  # the simulation copies C

if args.real:
    start_cameras(bot, C)

board_ids = cfg.BOARD_FRONT_IDS + cfg.BOARD_BACK_IDS
holder_ids = list(cfg.HOLDER_ARUCO[args.color])


def show(window, rgb):
    """Show an RGB(A) image."""
    cv2.imshow(window, cv2.resize(cv2.cvtColor(rgb[..., :3], cv2.COLOR_RGB2BGR), None, fx=2, fy=2,
                                  interpolation=cv2.INTER_NEAREST))


def mosaic(patches, visible, cols):
    """Patches in a grid, not visible ones grey."""
    tiles = [np.pad(p if v else np.full_like(p, 128), ((1, 1), (1, 1), (0, 0))) for p, v in zip(patches, visible)]
    return np.vstack([np.hstack(tiles[i:i + cols]) for i in range(0, len(tiles), cols)])


c4.settle(bot, C, 2.0)  # let the cameras settle before going

if not localization.look_above(bot, C, holder_ids):  # wrist camera above the holder, looking down
    print("no path above the holder: the wrist camera looks from here")

print("board: X black, O orange")
last = None
while True:
    bot.sync(C, 0.1)
    views = masking.capture(bot, C, args.real)
    holder = masking.capture(bot, C, args.real, [WRIST_CAMERA])[0]
    keys = [localization.show_markers(v.name, v.rgb, v.markers) for v in views + [holder]]

    board = masking.best_view(C, views, board_ids)
    report = [(f"board: {board.name}, skew {masking.skew(C, board, board_ids):.0f} deg" if board
               else "board: no side camera sees 2 markers") +
              f" | holder markers: {sorted(i for i in holder_ids if i in holder.markers)}"]

    if board is not None:
        crop, side = masking.crop_board(C, board)
        if crop is not None:
            crop = masking.flip_back(crop, side)
            cells, visible = masking.mask_board(crop)
            position = Position()
            position.board = board_reader.encode_board(cells).T.tolist()  # board[col][row], as the solver
            report.append(str(position))
            if not visible.all():
                report.append(f"not visible: {int((~visible).sum())} cells")
            show("board", crop)
            show("board cells", mosaic(cells[::-1].reshape(-1, *cells.shape[2:]), visible[::-1].ravel(), cfg.COLS))
    crop = masking.crop_holder(C, holder, args.color)
    if crop is not None:
        slots, visible = masking.mask_holder(crop)
        discs = board_reader.encode_holder(slots)
        report.append("holder: " + "".join(("B" if d else ".") if v else "?" for d, v in zip(discs, visible)))
        show("holder", crop)
        show("holder slots", mosaic(slots, visible, cfg.DISCS_PER_ROW))

    if report != last:  # print only changes
        print("\n".join(report) + "\n")
        last = report

    if any(k in (ord("q"), 27) for k in keys) or cv2.waitKey(1) & 0xFF in (ord("q"), 27):
        break

cv2.destroyAllWindows()
bot.moveTo(q_home, timeCost=2.0)
bot.wait(C, forKeyPressed=False)
del bot
