import numpy as np

# frames
GRID_FRAME = "grid"
BOARD_FRAME = "board"
HOLDER_FRAMES = {"black": "holder_black"}

# disc params
DISC_D = 0.030  # diameter
DISC_T = 0.008  # thickness
DISC_MASS = 0.006

# disc colors
BLACK_HSV = [((0, 0, 0), (179, 255, 12)), ((0, 0, 0), (179, 128, 60))]
YELLOW_HSV = [((10, 100, 13), (40, 255, 255))]

# grid (grid frame = cell A0 (bottom-left))
COLS = 7
ROWS = 6

GRID_W = 0.245  # width (x)
GRID_D = 0.0176  # depth (y)
GRID_H = 0.190  # height (z)

SLOT_W = 0.0096  # disc channel width between the plates (y)
HOLE_D = 0.026  # viewing holes in the plates

COL_PITCH = 0.035  # x
ROW_PITCH = 0.030  # z

GRID_TOP = 0.165  # top of the grid above the grid frame
BOARD_TOP = 0.170  # top of the towers (highest point of the board) above the grid frame

COL_X0 = 0  # x of column 0
COL_Y0 = 0  # y of the slot center
ROW_Z0 = 0  # z of row 0

GRID_OFFSET = [0.042, -0.0493, 0.0307]  # grid frame in the board frame

# towers (board frame)
TOWER_LEFT_X = 0.0
TOWER_RIGHT_X = 0.294

# ArUco markers: dictionary and ids
ARUCO_DICT = "DICT_5X5_50"  # cv2.aruco.<ARUCO_DICT>: the printed markers, and what the rai simulation renders
ARUCO_SIZE = 0.040  # sticker

# board ArUco (board frame = ArUco 0); each group TL TR BR BL as seen from its side
BOARD_BASE_IDS = (0, 1, 2, 3)  # feet tops, facing up (front at the bottom)
BOARD_FRONT_IDS = (4, 5, 6, 7)  # post faces on the robot side, facing -y
BOARD_BACK_IDS = (8, 9, 10, 11)  # post faces on the far side, facing +y
BOARD_ARUCO = {  # id: center in the board frame
    0: [0.0, 0.0, 0.0],
    1: [0.294, 0.0, 0.0],
    2: [0.294, -0.0986, 0.0],
    3: [0.0, -0.0986, 0.0],
    4: [0.0, -0.0574, 0.1802],
    5: [0.294, -0.0574, 0.1802],
    6: [0.294, -0.0574, 0.0467],
    7: [0.0, -0.0574, 0.0467],
    8: [0.294, -0.0412, 0.1802],
    9: [0.0, -0.0412, 0.1802],
    10: [0.0, -0.0412, 0.0467],
    11: [0.294, -0.0412, 0.0467],
}

GRID_ABOVE_TABLE = 0.042  # grid frame (cell A0 center) above the table top

# holder ArUco (holder frame = ArUco 12), TL TR BR BL seen from above
HOLDER_ARUCO = {  # id: center in the holder frame
    "black": {12: [0.0, 0.0, 0.0], 13: [0.36, 0.0, 0.0], 14: [0.36, -0.055, 0.0], 15: [0.0, -0.055, 0.0]},
}

# disc holder (holder frame), 2 rows x 11 discs
DISCS_PER_ROW = 11
DISC_PITCH = 0.030  # along holder x
DISC_X0 = 0.030  # x of disc 0
DISC_Y0 = -0.010  # y of row 0 (discs 0..10)
DISC_ROW_PITCH = 0.035  # row 1 (discs 11..21) at y = DISC_Y0 - DISC_ROW_PITCH
DISC_REST_Z = -0.0003  # seated disc center relative to the holder frame
N_DISCS = 2 * DISCS_PER_ROW  # per color

# game
ROBOT_COLOR = "black"  # the robot's holder and discs (the human plays yellow)
LOOK_HEIGHT = 0.40  # gripper above the markers to localize the board / holder (wrist camera looking down)
STABLE = 3  # board reads in a row that agree on one new disc
STABLE_OTHER = 15  # ... on any other change, before the board is corrected by hand
UNSEEN = 30  # board reads without seeing the board, before asking
ROBOT_TIMEOUT = 10.0  # seconds to see the robot's disc in the board, else it plays again
ROBOT_TRIES = 2  # plays of one move before the board is corrected by hand

# real robot corrections (the simulation is exact)
WRIST_OFFSET = (0.0, 0.0)  # added to the wrist camera's marker positions (x, y)
TABLE_Z = 0.010  # real table top above the calibrated one: the board, holder and discs set this much higher


def _world(C, frame, p):
    T = C.getFrame(frame).getTransform()
    return T[:3, :3] @ np.asarray(p, float) + T[:3, 3]


def column_x(col):
    """x of column col (0..6) in the grid frame."""
    return COL_X0 + COL_PITCH * col


def row_z(row):
    """z of row (0 = bottom .. 5) in the grid frame."""
    return ROW_Z0 + ROW_PITCH * row


def column_top(C, col, hover=0.0):
    """World position on the slot center line, hover above the top of column col."""
    return _world(C, GRID_FRAME, [column_x(col), COL_Y0, GRID_TOP + hover])


def cell_center(C, col, row):
    """World position of the center of a disc sitting at (col, row)."""
    return _world(C, GRID_FRAME, [column_x(col), COL_Y0, row_z(row)])


def holder_axis(C, color):
    """World direction of the holder's x axis = the axis of its discs (the fingers close along it)."""
    return C.getFrame(HOLDER_FRAMES[color]).getRotationMatrix()[:, 0]


def holder_slot(C, color, k):
    """World position of the center of seated disc k (0..21) in the black holder.

    k 0..10 is row 0 (next to markers 6-7 / 10-11), k 11..21 row 1,
    the same numbering as the disc_<color>_<k> frames in connect4.g.
    """
    row, i = divmod(k, DISCS_PER_ROW)
    x = DISC_X0 + i * DISC_PITCH
    y = DISC_Y0 - row * DISC_ROW_PITCH
    return _world(C, HOLDER_FRAMES[color], [x, y, DISC_REST_Z])
