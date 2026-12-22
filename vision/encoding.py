import cv2
import numpy as np

from utils import board_params as bp

EMPTY, BLACK, YELLOW = 0, 1, 2  # cell state


def classify_color(patch):
    """BLACK or YELLOW disc, else EMPTY (the green plastic or the background) of an RGBA patch.

    By the median colour of its pixels (alpha > 0): robust to noise and to a few other pixels.
    The green plastic stays saturated in the shade, so it is never taken for black.
    """
    inside = patch[..., 3] > 0
    if not inside.any():
        return EMPTY
    median = np.median(patch[..., :3][inside], axis=0).astype(np.uint8)
    hsv = cv2.cvtColor(median.reshape(1, 1, 3), cv2.COLOR_RGB2HSV)
    for state, ranges in ((BLACK, bp.BLACK_HSV), (YELLOW, bp.YELLOW_HSV)):
        if any(cv2.inRange(hsv, low, high)[0, 0] for low, high in ranges):
            return state
    return EMPTY


def encode_board(cells):
    """Board (ROWS x COLS, row 0 = bottom): EMPTY, BLACK or YELLOW; trust only the visible cells (mask_board)."""
    return np.array([[classify_color(c) for c in row] for row in cells])


def encode_holder(slots):
    """Discs in the holder (N_DISCS bool, numbered as holder_slot); trust only the visible slots (mask_holder)."""
    return np.array([classify_color(s) == BLACK for s in slots])
