import time

import numpy as np
import robotic as ry

import config as cfg
from robot.manip_helper import My_KOMO_Helper

GRIPPER = "gripper"
FINGER = "panda_finger_joint1"  # finger 2 mirrors finger 1; joint value = half the opening

OPEN_WIDTH = 0.016  # standard opening between the pads: disc (8 mm) + 4 mm each side

GRASP_Z = 0.015  # gripper frame above the disc center: the fingertips (10 mm below it) 4 mm above the holder
APPROACH = 0.06  # straight vertical approach height above a disc in the holder
SAFE_HEIGHT = 0.01  # held disc bottom above the board top (towers) while moving to a column
INSERT_DEPTH = 0.002  # disc bottom below the grid top when it is released: the tip is in the slot

MAX_JOINT_SPEED = 1.0  # rad/s, well below the Panda limits (~2.2 rad/s)
MAX_JOINT_ACC = 5.0  # rad/s^2, well below the Panda limits (~10 rad/s^2)
ARRIVED = 2e-3  # rad: the arm is at the end of a path (it lags behind its reference when the timing ends)
PASSING = 1e-2  # rad: at the end of a path followed by another one (no grasp / release there)
POLL = 0.02  # s between two checks while waiting for the arm / gripper


def vertical_aligned_with_axis(komo, times, axis=(0, 1, 0), scale=1e1):
    """Gripper pointing down, turned about world z so the fingers close along axis (default world y).

    axis None: only pointing down, turned freely about z
    """
    komo.addObjective(times, ry.FS.vectorZ, [GRIPPER], ry.OT.eq, [scale], [0, 0, 1])  # pointing down
    if axis is not None:
        n = np.cross([0, 0, 1], axis)
        n = n / np.linalg.norm(n)
        komo.addObjective(times, ry.FS.vectorX, [GRIPPER], ry.OT.eq, [scale * n], [0])  # fingers along axis


def ik_vertical(C, pos, frame=GRIPPER, info="ik", axis=(0, 1, 0)):
    """Joints that put frame at pos with the gripper vertical, collision-free; None if infeasible.

    axis: world direction the fingers close along
    """
    h = My_KOMO_Helper(info)
    h.setup_inverse_kinematics(C)
    h.komo.addObjective([], ry.FS.position, [frame], ry.OT.eq, [1e1], pos)
    vertical_aligned_with_axis(h.komo, [], axis=axis)
    h.solve(verbose=0)
    return h.komo.getPath()[0] if h.feasible else None


def motion(C, q_target, vertical=(0.0, 1.0), line_xy=None, info="motion", axis=(0, 1, 0)):
    """Collision-free path from the current joints of C to q_target.

    vertical: time interval (phase 0..1) in which the gripper must point down, None for nowhere
    line_xy:  keep the gripper on the vertical line through this (x, y) the whole way
    axis:     world direction the fingers close along while vertical, None to let the gripper turn about z
    """
    if q_target is None:
        return None
    h = My_KOMO_Helper(info)
    h.setup_point_to_point_motion(C, q_target, collision_scale=1e1)
    if vertical is not None:
        vertical_aligned_with_axis(h.komo, list(vertical), axis=axis)
    if line_xy is not None:
        h.komo.addObjective([0.0, 1.0], ry.FS.position, [GRIPPER], ry.OT.eq, [[1e1, 0, 0], [0, 1e1, 0]],
                            [line_xy[0], line_xy[1], 0])
    h.solve(verbose=0)
    return h.path if h.feasible else None


def grasp_disc(C, disc_pos, info="grasp", axis=(0, 1, 0)):
    """Plan the grasp of a disc standing at disc_pos (disc center, world), e.g. cfg.holder_slot(C, "black", k).

    Returns (to_above, down): to APPROACH above the grasp pose (vertical at the end), then
    straight down until the pads hold the top of the disc; None if not feasible.
    Plans with the finger opening C has now: open the gripper first (open_gripper syncs C).
    axis: world direction the fingers close along = the disc's axis, e.g. cfg.holder_axis(C, "black")
    """
    q0 = C.getJointState()
    p_grasp = np.asarray(disc_pos, float) + [0, 0, GRASP_Z]
    p_above = p_grasp + [0, 0, APPROACH]
    q_above = ik_vertical(C, p_above, info=info + " above", axis=axis)
    to_above = motion(C, q_above, vertical=(0.7, 1.0), info=info + " to above", axis=axis)
    if to_above is None:
        return None

    C.setJointState(q_above)
    down = motion(C, ik_vertical(C, p_grasp, info=info + " ik", axis=axis), line_xy=p_grasp, info=info + " down",
                  axis=axis)
    C.setJointState(q0)
    return None if down is None else (to_above, down)


def goto_column(C, col, disc=None, info="column", grasp_axis=(0, 1, 0)):
    """Plan bringing the held disc to the opening of column col, the gripper vertical all the way.

    Returns (up, over, down), or None if not feasible:
      up    straight up until the disc bottom is SAFE_HEIGHT above the board top (towers)
      over  at that height to above the column
      down  straight down until the disc tip is INSERT_DEPTH into the slot of column col
    With disc (attached to the gripper in C, see close_gripper) the targets are on the disc itself
    and the disc is collision-checked; without it the disc is taken to be GRASP_Z below the gripper.
    grasp_axis: the fingers' direction at the grasp (the holder's axis): kept on the way up, turned to world y
    (the board's axis) on the way over
    """
    q0 = C.getJointState()
    frame, off = (disc, 0.0) if disc is not None else (GRIPPER, GRASP_Z)
    board_top = cfg.BOARD_TOP - cfg.GRID_TOP  # towers above the grid top
    above = cfg.column_top(C, col, board_top + SAFE_HEIGHT + cfg.DISC_D / 2) + [0, 0, off]  # disc centre above the column
    drop = cfg.column_top(C, col, cfg.DISC_D / 2 - INSERT_DEPTH) + [0, 0, off]  # disc centre at the release
    p_now = C.getFrame(frame).getPosition()
    paths = []
    # holding a disc the gripper is already vertical (it must stay so: the disc is in the holder);
    # without one (e.g. from home) it turns vertical gradually instead of in the first step
    up_vertical = (0.0, 1.0) if disc is not None else (0.7, 1.0)
    board_axis = C.getFrame(cfg.BOARD_FRAME).getRotationMatrix()[:, 1]  # across the slot (world y if not turned)
    turn = not np.allclose(np.abs(grasp_axis), np.abs(board_axis))  # holder not along the board
    for name, target, line, vertical, axis_ik, axis_path in (
            ("up", [p_now[0], p_now[1], above[2]], True, up_vertical, grasp_axis, grasp_axis),
            ("over", above, False, (0.0, 1.0), board_axis, None if turn else board_axis),
            ("down", drop, True, (0.0, 1.0), board_axis, board_axis)):
        q = ik_vertical(C, target, frame=frame, info=f"{info} {name}", axis=axis_ik)
        path = motion(C, q, vertical=vertical, line_xy=C.getFrame(GRIPPER).getPosition() if line else None,
                      info=f"{info} {name}", axis=axis_path)
        if path is None:
            C.setJointState(q0)
            return None
        paths.append(path)
        C.setJointState(path[-1])
    C.setJointState(q0)
    return tuple(paths)


def out_of_reach(C, color, slots=(), board=True):
    """The first board column (if board) or holder slot k of slots with no vertical IK at its grasp / release pose,
    e.g. "board column 6"; None if all are in reach."""
    if board:
        axis = C.getFrame(cfg.BOARD_FRAME).getRotationMatrix()[:, 1]
        for col in range(cfg.COLS):
            drop = cfg.column_top(C, col, cfg.DISC_D / 2 - INSERT_DEPTH) + [0, 0, GRASP_Z]
            if ik_vertical(C, drop, info="reach", axis=axis) is None:
                return f"board column {col}"
    for k in slots:
        above = cfg.holder_slot(C, color, k) + [0, 0, GRASP_Z + APPROACH]
        if ik_vertical(C, above, info="reach", axis=cfg.holder_axis(C, color)) is None:
            return f"holder slot {k}"
    return None


def settle(bot, C, seconds):
    """Keep C synced for seconds (the arm settles, the camera images catch up)."""
    t0 = time.time()
    while time.time() - t0 < seconds:
        bot.sync(C, 0.1)


def wait_arrived(bot, C, q, tol=ARRIVED, timeout=3.0):
    """Wait until the motion's timing ended and all joints are within tol [rad] of q (at most timeout s more)."""
    bot.wait(C, forKeyPressed=False, forTimeToEnd=True)
    t0 = time.time()  # the timing ended, the arm still lags (in the simulation ~0.03 rad: a disc released too high)
    while np.abs(C.getJointState() - q).max() > tol and time.time() - t0 < timeout:
        bot.sync(C, POLL)


def execute(bot, C, path, timeout=3.0, tol=ARRIVED):
    """Run a planned path and wait until the arm is at its end (joints within tol, at most timeout s more).

    Timed so that no joint is faster than MAX_JOINT_SPEED or accelerates more than MAX_JOINT_ACC
    (too fast and the real Panda stops with a reflex error: red light).
    """
    q = np.array(path)
    dq = np.abs(np.diff(q, axis=0)).max()  # biggest joint change between two waypoints
    ddq = np.abs(np.diff(q, 2, axis=0)).max()  # ... and of that change between two steps
    dt = max(dq / MAX_JOINT_SPEED, np.sqrt(ddq / MAX_JOINT_ACC))  # time between two waypoints
    bot.move(path, [dt * len(path)])
    wait_arrived(bot, C, q[-1], tol, timeout)


def execute_all(bot, C, paths):
    """Run the paths one after the other, settling precisely (ARRIVED) only after the last one."""
    for i, path in enumerate(paths):
        execute(bot, C, path, tol=ARRIVED if i == len(paths) - 1 else PASSING)


def start(bot, C):
    """The arm home and, meanwhile, the gripper (which may start fully open) to OPEN_WIDTH. From here on it only
    alternates between OPEN_WIDTH (open_gripper) and the disc's thickness (close_gripper)."""
    bot.gripperMove(ry._left, width=OPEN_WIDTH)
    bot.home(C)
    while not bot.gripperDone(ry._left):
        bot.sync(C, POLL)
    bot.sync(C)


def close_gripper(bot, C, disc=None, force=10.0):
    """Close on the disc and attach it to the gripper in the planning model."""
    if disc is None:
        bot.gripperMove(ry._left, width=cfg.DISC_T)
    else:
        bot.gripperCloseGrasp(ry._left, disc, force=force, width=cfg.DISC_T)
    while not bot.gripperDone(ry._left):
        bot.sync(C, POLL)
    bot.sync(C)
    if disc is not None:
        C.attach(GRIPPER, disc)


def open_gripper(bot, C, disc=None, width=OPEN_WIDTH):
    """Open the gripper to width (default OPEN_WIDTH, not fully); a held disc is detached from the gripper in the
    planning model."""
    bot.gripperMove(ry._left, width=width)
    while not bot.gripperDone(ry._left):
        bot.sync(C, POLL)
    bot.sync(C)
    if disc is not None:
        C.getFrame(disc).unLink()
