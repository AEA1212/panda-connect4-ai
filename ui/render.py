import textwrap

import cv2
import numpy as np

from solver.connect4_bitboard import Position

WIDTH, HEIGHT = Position.WIDTH, Position.HEIGHT
LEVEL_NAMES = {1: "easy", 2: "middle", 3: "perfect"}

CELL = 76  # pixels per board cell
PAD = 16
HEADER = 70
FOOTER = 40
LOG_W = 430
BOARD_W, BOARD_H = WIDTH * CELL, HEIGHT * CELL
IMG_W = PAD + BOARD_W + PAD + LOG_W + PAD
IMG_H = HEADER + BOARD_H + FOOTER

# colors (BGR) as in the scene: green board, black robot discs, yellow human discs
BG = (238, 236, 232)
BOARD = (51, 140, 26)  # scene grid color [0.1, 0.55, 0.2]
BOARD_HOVER = (80, 170, 52)
HOLE = (246, 246, 242)
DISC = {  # role: (fill, highlight ring, outline)
    "robot": ((38, 34, 32), (78, 74, 72), (20, 18, 16)),
    "human": ((24, 192, 247), (90, 220, 255), (10, 140, 196)),
}
SAMPLED = (235, 105, 25)  # blue: cell chosen by the solver
PLAYED = (40, 40, 225)  # red: last played cell
TEXT = (45, 45, 45)
DIM = (125, 125, 125)
WIN = (30, 110, 20)
LOG_COLORS = {"default": TEXT, "black": (0, 0, 0), "gray": DIM, "red": (40, 40, 200), "green": WIN,
              "blue": (200, 90, 20), "orange": (20, 120, 230)}
FONT = cv2.FONT_HERSHEY_SIMPLEX
RADIUS = int(CELL * 0.4)


def window_closed(name: str) -> bool:
    """True once the window was closed (with the Qt backend, a closed window raises instead of returning 0)."""
    try:
        return cv2.getWindowProperty(name, cv2.WND_PROP_VISIBLE) < 1
    except cv2.error:
        return True


def column_height(p: Position, col: int) -> int:
    """Number of discs in the column (= row of the next disc)."""
    return bin((p.mask >> col * (HEIGHT + 1)) & ((1 << HEIGHT) - 1)).count("1")


def column_at(x: int, y: int) -> int | None:
    """Board column under the pixel (x, y), None outside the board."""
    if PAD <= x < PAD + BOARD_W and HEADER <= y < HEADER + BOARD_H:
        return (x - PAD) // CELL
    return None


def cell_at(x: int, y: int) -> tuple[int, int] | None:
    """Board cell (col, row) under the pixel (x, y), None outside the board."""
    col = column_at(x, y)
    return None if col is None else (col, HEIGHT - 1 - (y - HEADER) // CELL)


def cell_center(col: int, row: int) -> tuple[int, int]:
    return PAD + col * CELL + CELL // 2, HEADER + (HEIGHT - 1 - row) * CELL + CELL // 2


def format_scores(scores: list) -> str:
    """Scores of columns 0..6 (x: full column)."""
    return " ".join("x" if s is None else f"{s:+d}" for s in scores)


def _text(img, text, org, scale=0.5, color=TEXT, thickness=1):
    cv2.putText(img, text, org, FONT, scale, color, thickness, cv2.LINE_AA)


def _disc(img, center, radius, role):
    fill, highlight, outline = DISC[role]
    cv2.circle(img, center, radius, fill, -1, cv2.LINE_AA)
    cv2.circle(img, center, int(radius * 0.72), highlight, 2, cv2.LINE_AA)
    cv2.circle(img, center, radius, outline, 1, cv2.LINE_AA)


def log_color(color: str | tuple | None) -> tuple:
    """Log color: None (default text), a name of LOG_COLORS or a BGR tuple."""
    if color is None:
        return TEXT
    return LOG_COLORS[color] if isinstance(color, str) else tuple(color)


def draw(p: Position, title: str, status: str, logs: list, names: tuple[str, str], roles: tuple[str, str],
         help_text: str = "", sampled: int | None = None, last: tuple[int, int] | None = None,
         hover: int | None = None) -> np.ndarray:
    """Board of p with the cell chosen by the solver (sampled column), the last played (col, row) and the log.

    names, roles: of the first and second player; a role ("robot" or "human") gives the disc color.
    logs: entries text or (text, color), color as in log_color().
    """
    img = np.full((IMG_H, IMG_W, 3), BG, np.uint8)
    _text(img, title, (PAD, 28), 0.7, TEXT, 2)
    _text(img, status, (PAD, 56), 0.6, WIN if "win" in status or "draw" in status else TEXT)

    # who plays which color
    x = PAD + BOARD_W + PAD
    for name, role in zip(names, roles):
        _disc(img, (x + 10, 48), 10, role)
        _text(img, name, (x + 26, 54), 0.55)
        x += 40 + 11 * len(name)

    # board
    cv2.rectangle(img, (PAD, HEADER), (PAD + BOARD_W - 1, HEADER + BOARD_H - 1), BOARD, -1)
    if hover is not None:
        cv2.rectangle(img, (PAD + hover * CELL, HEADER), (PAD + (hover + 1) * CELL - 1, HEADER + BOARD_H - 1), BOARD_HOVER, -1)
    for col in range(WIDTH):
        for row in range(HEIGHT):
            player = p.cell(col, row)
            if player:
                _disc(img, cell_center(col, row), RADIUS, roles[player - 1])
            else:
                cv2.circle(img, cell_center(col, row), RADIUS, HOLE, -1, cv2.LINE_AA)
        _text(img, str(col), (PAD + col * CELL + CELL // 2 - 6, HEADER + BOARD_H + 24), 0.6, DIM)

    # markers: next cell of the column chosen by the solver, and the last played cell
    if sampled is not None and column_height(p, sampled) < HEIGHT:
        center = cell_center(sampled, column_height(p, sampled))
        cv2.circle(img, center, RADIUS + 2, SAMPLED, 4, cv2.LINE_AA)
        cv2.circle(img, center, 6, SAMPLED, -1, cv2.LINE_AA)
    if last is not None:
        cv2.circle(img, cell_center(*last), RADIUS + 3, PLAYED, 3, cv2.LINE_AA)

    # log panel: the last lines that fit
    x0, y0, x1, y1 = PAD + BOARD_W + PAD, HEADER, IMG_W - PAD, HEADER + BOARD_H
    cv2.rectangle(img, (x0, y0), (x1, y1), (255, 255, 255), -1)
    cv2.rectangle(img, (x0, y0), (x1, y1), (200, 200, 200), 1)
    _text(img, "log", (x0 + 10, y0 + 22), 0.55, DIM)
    lines = []  # (line, color) of the wrapped entries
    for entry in logs:
        text, color = (entry, None) if isinstance(entry, str) else entry
        lines += [(line, log_color(color)) for line in textwrap.wrap(text, 62, subsequent_indent="   ") or [""]]
    visible = (y1 - y0 - 40) // 20
    for i, (line, color) in enumerate(lines[-visible:]):
        _text(img, line, (x0 + 10, y0 + 46 + 20 * i), 0.45, color)
    _text(img, help_text, (x0, HEADER + BOARD_H + 24), 0.45, DIM)
    return img
