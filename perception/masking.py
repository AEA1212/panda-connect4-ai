PATCH = 32  # patch side [px]


def mask_board(rgb, cam, C):
    """One patch per cell, black outside the hole.

    Returns cells (ROWS x COLS x PATCH x PATCH x 3, row 0 = bottom) and visible (ROWS x COLS bool).
    """
    raise NotImplementedError


def mask_holder(rgb, cam, C, color):
    """One patch per slot of the color holder, black outside the disc.

    Returns slots (N_DISCS x PATCH x PATCH x 3) and visible (N_DISCS bool).
    """
    raise NotImplementedError
