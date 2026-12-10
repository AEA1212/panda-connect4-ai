import numpy as np
import robotic as ry

from utils import board_params as bp
from utils.manip_helper import My_KOMO_Helper

GRIPPER = "gripper"
FINGER = "panda_finger_joint1"   # finger 2 mirrors finger 1; joint value = half the opening

FINGER_PAD_Z = 0.010      # the finger pads reach 10 mm below the gripper frame
OPEN_WIDTH = 0.016        # opening between the pads next to other discs (holder pitch 30, disc 8, pads 16):

GRASP_Z = 0.010           # gripper frame above the disc center: pads 5 mm above the holder top, 10 mm of disc held
APPROACH = 0.06           # straight vertical approach height above a disc in the holder
SAFE_HEIGHT = 0.01        # held disc bottom above the board top (towers) while moving to a column
INSERT_DEPTH = 0.002      # disc bottom below the grid top when it is released: the tip is in the slot

MAX_JOINT_SPEED = 0.8     # rad/s, well below the Panda limits (~2.2 rad/s)
MAX_JOINT_ACC = 2.0       # rad/s^2, well below the Panda limits (~10 rad/s^2)

def vertical_aligned_with_axis(komo, times, axis=(0, 1, 0), scale=1e1):
    """Gripper pointing down, turned about world z so the fingers close along axis (default world y).
    """
    n = np.cross([0, 0, 1], axis)
    n = n / np.linalg.norm(n)
    komo.addObjective(times, ry.FS.vectorZ, [GRIPPER], ry.OT.eq, [scale], [0, 0, 1])      # pointing down
    komo.addObjective(times, ry.FS.vectorX, [GRIPPER], ry.OT.eq, [scale * n], [0])        # fingers along axis


def ik_vertical(C, pos, frame=GRIPPER, info="ik"):
    """Joints that put frame at pos with the gripper vertical, collision-free; None if infeasible."""
    h = My_KOMO_Helper(info)
    h.setup_inverse_kinematics(C)
    h.komo.addObjective([], ry.FS.position, [frame], ry.OT.eq, [1e1], pos)
    vertical_aligned_with_axis(h.komo, [])
    h.solve(verbose=0)
    return h.komo.getPath()[0] if h.feasible else None


def motion(C, q_target, vertical=(0.0, 1.0), line_xy=None, info="motion"):
    """Collision-free path from the current joints of C to q_target.

    vertical: time interval (phase 0..1) in which the gripper must point down, None for nowhere
    line_xy:  keep the gripper on the vertical line through this (x, y) the whole way
    """
    if q_target is None:
        return None
    h = My_KOMO_Helper(info)
    h.setup_point_to_point_motion(C, q_target, collision_scale=1e1)
    if vertical is not None:
        vertical_aligned_with_axis(h.komo, list(vertical))
    if line_xy is not None:
        h.komo.addObjective([0.0, 1.0], ry.FS.position, [GRIPPER], ry.OT.eq, [[1e1, 0, 0], [0, 1e1, 0]],
                            [line_xy[0], line_xy[1], 0])
    h.solve(verbose=0)
    return h.path if h.feasible else None


def grasp_disc(C, disc_pos, info="grasp"):
    """Plan the grasp of a disc standing at disc_pos (disc center, world), e.g. bp.holder_slot(C, "red", k).

    Returns (to_above, down): to APPROACH above the grasp pose (vertical at the end), then
    straight down until the pads hold the top of the disc; None if not feasible.
    Plans with the finger opening C has now: open the gripper first (open_gripper syncs C).
    """
    q0 = C.getJointState()
    p_grasp = np.asarray(disc_pos, float) + [0, 0, GRASP_Z]
    p_above = p_grasp + [0, 0, APPROACH]
    q_above = ik_vertical(C, p_above, info=info + " above")
    to_above = motion(C, q_above, vertical=(0.7, 1.0), info=info + " to above")
    if to_above is None:
        return None

    C.setJointState(q_above)
    down = motion(C, ik_vertical(C, p_grasp, info=info + " ik"), line_xy=p_grasp, info=info + " down")
    C.setJointState(q0)
    return None if down is None else (to_above, down)


def goto_column(C, col, disc=None, info="column"):
    """Plan bringing the held disc to the opening of column col, the gripper vertical all the way.

    Returns (up, over, down), or None if not feasible:
      up    straight up until the disc bottom is SAFE_HEIGHT above the board top (towers)
      over  at that height to above the column
      down  straight down until the disc tip is INSERT_DEPTH into the slot of column col
    With disc (attached to the gripper in C, see close_gripper) the targets are on the disc itself
    and the disc is collision-checked; without it the disc is taken to be GRASP_Z below the gripper.
    """
    q0 = C.getJointState()
    frame, off = (disc, 0.0) if disc is not None else (GRIPPER, GRASP_Z)
    board_top = bp.BOARD_TOP - bp.GRID_TOP                                     # towers above the grid top
    above = bp.column_top(C, col, board_top + SAFE_HEIGHT + bp.DISC_D / 2) + [0, 0, off]  # disc centre above the column
    drop = bp.column_top(C, col, bp.DISC_D / 2 - INSERT_DEPTH) + [0, 0, off]            # disc centre at the release
    p_now = C.getFrame(frame).getPosition()
    paths = []
    # holding a disc the gripper is already vertical (it must stay so: the disc is in the holder);
    # without one (e.g. from home) it turns vertical gradually instead of in the first step
    up_vertical = (0.0, 1.0) if disc is not None else (0.7, 1.0)
    for name, target, line, vertical in (("up", [p_now[0], p_now[1], above[2]], True, up_vertical),
                                         ("over", above, False, (0.0, 1.0)),
                                         ("down", drop, True, (0.0, 1.0))):
        q = ik_vertical(C, target, frame=frame, info=f"{info} {name}")
        path = motion(C, q, vertical=vertical, line_xy=C.getFrame(GRIPPER).getPosition() if line else None,
                      info=f"{info} {name}")
        if path is None:
            C.setJointState(q0)
            return None
        paths.append(path)
        C.setJointState(path[-1])
    C.setJointState(q0)
    return tuple(paths)


def execute(bot, C, path):
    """Run a planned path and wait until it is done.

    Timed so that no joint is faster than MAX_JOINT_SPEED or accelerates more than MAX_JOINT_ACC
    (too fast and the real Panda stops with a reflex error: red light).
    """
    q = np.array(path)
    dq = np.abs(np.diff(q, axis=0)).max()              # biggest joint change between two waypoints
    ddq = np.abs(np.diff(q, 2, axis=0)).max()          # ... and of that change between two steps
    dt = max(dq / MAX_JOINT_SPEED, np.sqrt(ddq / MAX_JOINT_ACC))   # time between two waypoints
    bot.move(path, [dt * len(path)])
    bot.wait(C, forKeyPressed=False, forTimeToEnd=True)


def close_gripper(bot, C, disc, force=10.0):
    """Close on the disc and attach it to the gripper in the planning model."""
    bot.gripperCloseGrasp(ry._left, disc, force=force, width=bp.DISC_T)
    while not bot.gripperDone(ry._left):
        bot.sync(C, 0.1)
    C.attach(GRIPPER, disc)


def open_gripper(bot, C, disc=None):
    """Open the gripper (BotOp default width); a held disc is detached from the gripper in the planning model."""
    bot.gripperMove(ry._left)
    while not bot.gripperDone(ry._left):
        bot.sync(C, 0.1)
    if disc is not None:
        C.getFrame(disc).unLink()
