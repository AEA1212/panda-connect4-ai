UNKNOWN, EMPTY, RED, YELLOW = -1, 0, 1, 2

# HSV ranges in OpenCV units (H 0..179, S, V 0..255): ((h_lo, h_hi), s_min, v_min)
RED_HSV = [((0, 10), 120, 40), ((170, 179), 120, 40)]
YELLOW_HSV = [((18, 38), 120, 40)]
MIN_FRACTION = 0.3  # of the patch pixels


def classify_color(patch):
    """EMPTY, RED or YELLOW of one masked patch."""
    raise NotImplementedError


def encode_board(cells, visible):
    """Board (ROWS x COLS): EMPTY, RED, YELLOW, or UNKNOWN where not visible."""
    raise NotImplementedError


def encode_holder(slots, visible):
    """Discs in the holder (N_DISCS bool)."""
    raise NotImplementedError
