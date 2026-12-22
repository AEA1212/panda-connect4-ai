"""Colour of the masked patches (vision.masking) and the board / holder state from them."""
import cv2
import numpy as np

UNKNOWN, EMPTY, BLACK, YELLOW = -1, 0, 1, 2  # cell / slot state; discs: black (robot), yellow (human)
BOARD, BACKGROUND = 3, 4  # colour of an empty patch: green (board / holder plastic), anything else

# HSV ranges (OpenCV: H 0..179, S and V 0..255) as (low, high), checked in this order
COLORS = {
    BLACK: [((0, 0, 0), (179, 255, 12)), ((0, 0, 0), (179, 128, 60))],  # near black (any hue), or dark and greyish
    YELLOW: [((10, 100, 13), (40, 255, 255))],  # down to orange (white balance)
    BOARD: [((41, 80, 13), (90, 255, 255))],  # green: stays saturated in the shade, unlike black
}


def classify_color(patch):
    """BLACK or YELLOW (a disc), BOARD (green plastic) or BACKGROUND (anything else, a mix) of an RGBA patch.

    By the median colour of its pixels (alpha > 0): robust to noise and to a minority of other pixels.
    """
    inside = patch[..., 3] > 0
    if not inside.any():
        return BACKGROUND
    median = np.median(patch[..., :3][inside], axis=0).astype(np.uint8)
    hsv = cv2.cvtColor(median.reshape(1, 1, 3), cv2.COLOR_RGB2HSV)
    for color, ranges in COLORS.items():
        if any(cv2.inRange(hsv, low, high)[0, 0] for low, high in ranges):
            return color
    return BACKGROUND


def encode(patches, visible):
    """State of each patch: BLACK, YELLOW, EMPTY (green or background), or UNKNOWN where not visible."""
    colors = [classify_color(p) if v else UNKNOWN for p, v in zip(patches, visible)]
    return np.array([c if c in (BLACK, YELLOW, UNKNOWN) else EMPTY for c in colors])


def encode_board(cells, visible):
    """Board (ROWS x COLS, row 0 = bottom): BLACK, YELLOW, EMPTY, or UNKNOWN where not visible."""
    return encode(cells.reshape(-1, *cells.shape[2:]), visible.ravel()).reshape(visible.shape)


def encode_holder(slots, visible):
    """Holder slots (N_DISCS, numbered as holder_slot): BLACK, YELLOW, EMPTY, or UNKNOWN where not visible."""
    return encode(slots, visible)
