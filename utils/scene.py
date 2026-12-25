import numpy as np
import robotic as ry

from utils import ROOT
from utils import board_params as bp

SCENE = {"sim": ROOT / "calibration/scenes/single_right/scene_calib.yml",
         "real": ROOT / "calibration/scenes/single_right/scene_real.yml"}   # lab computer's calibration + our board
YELLOW_RGB = [0.95, 0.8, 0.1]  # simulated human discs


def load_scene(real=False) -> ry.Config:
    C = ry.Config()
    C.addFile(str(SCENE["real" if real else "sim"]))
    # Remove the lab scene's example objects ( like assig. 3)
    frame_names = C.getFrameNames()
    for name in ["cube", "ar1", "obj"]:
        if name in frame_names:
            C.delFrame(C.getFrame(name))
    return C


def human_disc(C, i):
    """Simulation: the human's yellow disc i (frame disc_yellow_<i>), added to C if not there yet."""
    name = f"disc_yellow_{i}"
    if name in C.getFrameNames():
        return C.getFrame(name)
    f = C.addFrame(name)
    f.setShape(ry.ST.cylinder, [bp.DISC_T, bp.DISC_D / 2]).setColor(YELLOW_RGB).setContact(1).setMass(bp.DISC_MASS)
    return f


def add_human_discs(C, n=bp.N_DISCS):
    """Simulation: n human discs lying on the table behind the board (before BotOp: the simulation copies C)."""
    table_top = C.getFrame(bp.GRID_FRAME).getPosition()[2] - bp.GRID_ABOVE_TABLE
    for i in range(n):
        human_disc(C, i).setPosition([0.05 + 0.04 * (i % 11), 0.45 + 0.05 * (i // 11), table_top + bp.DISC_T / 2])


def put_in_board(C, f, col, row):
    """Pose the disc frame f in the board cell (col, row), its axis across the slot (grid y); returns the pose."""
    R = C.getFrame(bp.GRID_FRAME).getRotationMatrix() @ np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])
    f.setPosition(bp.cell_center(C, col, row))
    f.setRotationMatrix(R)
    return f.getPose()


def set_board(C, state, color="black"):
    """Simulation: put discs in the board as state (ROWS x COLS, row 0 = bottom: 0 empty, 1 black, 2 yellow).
    """
    n_black = n_yellow = 0
    for row, col in zip(*np.nonzero(state)):
        if state[row, col] == 1:
            f = C.getFrame(f"disc_{color}_{n_black}")
            n_black += 1
        else:
            f = human_disc(C, n_yellow)
            n_yellow += 1
        put_in_board(C, f, col, row)
