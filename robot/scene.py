import numpy as np
import robotic as ry

import config as cfg
from robot import ROOT
from robot import connect4_helper as c4

SCENE = {"sim": ROOT / "calibration/scenes/single_right/scene_calib.yml",
         "real": ROOT / "calibration/scenes/single_right/scene_real.yml"}   # lab computer's calibration + our board
ORANGE_RGB = [1.0, 0.45, 0.05]  # simulated human discs


def load_scene(real=False) -> ry.Config:
    C = ry.Config()
    C.addFile(str(SCENE["real" if real else "sim"]))
    # Remove the lab scene's example objects ( like assig. 3)
    frame_names = C.getFrameNames()
    for name in ["cube", "ar1", "obj"]:
        if name in frame_names:
            C.delFrame(C.getFrame(name))
    if not real:  # the model's gripper starts fully open (80 mm): start at the standard opening instead
        C.getFrame(c4.FINGER).setJointState([c4.OPEN_WIDTH / 2])
    if real:  # the real table top is higher than calibrated
        for name in [cfg.BOARD_FRAME, *cfg.HOLDER_FRAMES.values()] + [n for n in frame_names if n.startswith("disc_")]:
            f = C.getFrame(name)
            f.setPosition(f.getPosition() + [0, 0, cfg.TABLE_Z])
    return C


def human_disc(C, i):
    """Simulation: the human's orange disc i (frame disc_orange_<i>), added to C if not there yet."""
    name = f"disc_orange_{i}"
    if name in C.getFrameNames():
        return C.getFrame(name)
    f = C.addFrame(name)
    f.setShape(ry.ST.cylinder, [cfg.DISC_T, cfg.DISC_D / 2]).setColor(ORANGE_RGB).setContact(1).setMass(cfg.DISC_MASS)
    return f


def add_human_discs(C, n=cfg.N_DISCS):
    """Simulation: n human discs lying on the table behind the board (before BotOp: the simulation copies C)."""
    table_top = C.getFrame(cfg.GRID_FRAME).getPosition()[2] - cfg.GRID_ABOVE_TABLE
    for i in range(n):
        human_disc(C, i).setPosition([0.05 + 0.04 * (i % 11), 0.45 + 0.05 * (i // 11), table_top + cfg.DISC_T / 2])


def put_in_board(C, f, col, row):
    """Pose the disc frame f in the board cell (col, row), its axis across the slot (grid y); returns the pose."""
    R = C.getFrame(cfg.GRID_FRAME).getRotationMatrix() @ np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])
    f.setPosition(cfg.cell_center(C, col, row))
    f.setRotationMatrix(R)
    return f.getPose()


def disc_cell(C, name):
    """Board cell (col, row) of the disc frame name, None if it is not in the board."""
    T = C.getFrame(cfg.GRID_FRAME).getTransform()
    x = np.linalg.inv(T[:3, :3]) @ (C.getFrame(name).getPosition() - T[:3, 3])
    col, row = round((x[0] - cfg.COL_X0) / cfg.COL_PITCH), round((x[2] - cfg.ROW_Z0) / cfg.ROW_PITCH)
    in_slot = abs(x[1] - cfg.COL_Y0) < cfg.SLOT_W / 2 and 0 <= col < cfg.COLS and 0 <= row < cfg.ROWS
    return (col, row) if in_slot else None


def spare_disc(C, color):
    """Simulation: the last disc_<color>_* frame not in the board (the robot takes holder discs from the first)."""
    return [n for n in C.getFrameNames() if n.startswith(f"disc_{color}_") and disc_cell(C, n) is None][-1]


def teleport(bot, C, name, pose, tries=10):
    """Simulation: the disc frame name to pose; False if it did not get there (the physics ignores a teleport
    while it steps: retried)."""
    for _ in range(tries):
        bot.cheat_setFramePose(name, list(pose))
        bot.sync(C, 0.1)
        if np.linalg.norm(C.getFrame(name).getPosition() - np.asarray(pose[:3])) < 0.01:
            return True
    return False


def drop_in(bot, C, name, col, row):
    """Simulation: the disc frame name teleported into the board cell (col, row)."""
    return teleport(bot, C, name, put_in_board(C, C.getFrame(name), col, row))


def fall_behind(bot, C, name, col):
    """Simulation: the disc frame name onto the table behind column col, as a disc missing the slot."""
    T = C.getFrame(cfg.GRID_FRAME).getTransform()
    p = T[:3, :3] @ [cfg.column_x(col), cfg.COL_Y0 + 0.06, cfg.DISC_T / 2 - cfg.GRID_ABOVE_TABLE] + T[:3, 3]
    return teleport(bot, C, name, list(p) + [1, 0, 0, 0])


def take_out(bot, C, board):
    """Simulation: the discs whose cell board (ROWS x COLS: 0 empty, 1 black, 2 orange) has empty or of the other
    color, onto the table, as the human does; their names."""
    table = C.getFrame(cfg.GRID_FRAME).getPosition()[2] - cfg.GRID_ABOVE_TABLE
    out = []
    for name in C.getFrameNames():
        cell = disc_cell(C, name) if name.startswith("disc_") else None
        orange = name.startswith("disc_orange")
        if cell is not None and board[cell[1], cell[0]] != (2 if orange else 1):
            k = int(name.rsplit("_", 1)[1])
            teleport(bot, C, name, [0.50 if orange else 0.44, -0.5 + 0.04 * k, table + cfg.DISC_T / 2, 1, 0, 0, 0])
            out.append(name)
    return out


def move_markers(C, ids, shift):
    """Simulation test: the markers ids moved by shift (dx, dy) in C, before BotOp copies it; their poses before."""
    poses = {}
    for i in ids:
        f = C.getFrame(f"aruco_{i}")
        poses[f.name] = f.getPose()
        f.setPosition(f.getPosition() + [shift[0], shift[1], 0])
    return poses


def set_poses(C, poses, bot=None):
    """The frames of C back to poses; bot: also in the simulation."""
    for name, pose in poses.items():
        C.getFrame(name).setPose(pose)
        if bot is not None:
            bot.cheat_setFramePose(name, list(pose))


def set_board(C, state, color="black"):
    """Simulation: put discs in the board as state (ROWS x COLS, row 0 = bottom: 0 empty, 1 black, 2 orange).
    """
    n_black = n_orange = 0
    for row, col in zip(*np.nonzero(state)):
        if state[row, col] == 1:
            f = C.getFrame(f"disc_{color}_{n_black}")
            n_black += 1
        else:
            f = human_disc(C, n_orange)
            n_orange += 1
        put_in_board(C, f, col, row)
