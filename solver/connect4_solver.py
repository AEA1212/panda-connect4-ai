import ctypes
import math
import random
from pathlib import Path

import numpy as np

from solver.connect4_bitboard import Position

# native build (make) if there is one, else the portable build (make portable, committed)
_NATIVE = Path(__file__).parent / "libsolver_native.so"
_LIB = ctypes.CDLL(str(_NATIVE if _NATIVE.exists() else Path(__file__).parent / "libsolver.so"))
_LIB.c4_solve.argtypes = [ctypes.c_uint64, ctypes.c_uint64, ctypes.c_int, ctypes.POINTER(ctypes.c_uint64)]
_LIB.c4_solve.restype = ctypes.c_int
_LIB.c4_reset.argtypes = []
_LIB.c4_reset.restype = None

# opening book: exact scores of all positions with up to BOOK_DEPTH moves
BOOK_DEPTH = 12
_BOOK_PATH = Path(__file__).parent / f"book_{BOOK_DEPTH}.bin"
_BOOK = np.memmap(_BOOK_PATH, dtype="<u8", mode="r") if _BOOK_PATH.exists() else None

# center columns first (to choose between equal scores)
COLUMN_ORDER = [Position.WIDTH // 2 + (1 - 2 * (i % 2)) * (i + 1) // 2 for i in range(Position.WIDTH)]


def _mirror(bitboard: int) -> int:
    h1 = Position.HEIGHT + 1  # bits per column
    return sum(((bitboard >> c * h1) & ((1 << h1) - 1)) << (Position.WIDTH - 1 - c) * h1 for c in range(Position.WIDTH))


def book_score(p: Position) -> int | None:
    """Score from the opening book, None if the position is not in it (more than BOOK_DEPTH moves, or no book)."""
    if _BOOK is None or p.num_moves > BOOK_DEPTH:
        return None
    key = min(p.key(), _mirror(p.current_position) + _mirror(p.mask) + p.BOTTOM_MASK)
    i = int(np.searchsorted(_BOOK, np.uint64(key << 8)))  # first entry >= (key, score 0)
    if i < len(_BOOK) and int(_BOOK[i]) >> 8 == key:
        return (int(_BOOK[i]) & 0xFF) - 64
    return None


def search(p: Position) -> int:
    """Score of the position by the compiled search (the table is kept for the next searches)."""
    played = ctypes.c_uint64(0)
    score = _LIB.c4_solve(p.current_position, p.mask, p.num_moves, ctypes.byref(played))
    p.num_played += played.value  # visited positions, counted as the Python solvers do (for benchmarking)
    return score


def solve(p: Position) -> int:
    """Score of the position for the player to move: opening book up to BOOK_DEPTH moves, else the search."""
    score = book_score(p)
    return search(p) if score is None else score


def reset() -> None:
    """Empty the shared table (only to benchmark each position from scratch)."""
    _LIB.c4_reset()


def analyze(p: Position) -> list:
    """Score of each column for the player to move (None: full column); all searches share the table."""
    scores = []
    for col in range(p.WIDTH):
        if p.is_col_full(col):
            scores.append(None)
        elif p.is_winning_move(col):
            scores.append(p.get_discs_left())
        else:
            p.play(col)
            scores.append(- solve(p))
            p.undo()
    return scores


def best_move(p: Position) -> int:
    """Column with the best score (center first on equal scores)."""
    scores = analyze(p)
    return max((c for c in COLUMN_ORDER if scores[c] is not None), key=lambda c: scores[c])


# softmax temperature of each level: higher -> weaker moves are chosen more often (3 = perfect, no sampling)
LEVEL_TEMPERATURE = {1: 6.0, 2: 2.0}


def sample_move(p: Position, level: int, rng: random.Random | None = None) -> int:
    """Column for a difficulty level, 1 (easy), 2 (middle) or 3 (perfect, as best_move).

    Levels 1 and 2 sample a column with probability ~ exp((score - best score) / temperature), so better moves
    are more likely but weaker ones are sometimes played; a clearly winning move stays very likely even at level 1.
    """
    if level == 3:
        return best_move(p)
    scores = analyze(p)
    cols = [c for c in COLUMN_ORDER if scores[c] is not None]
    best = max(scores[c] for c in cols)
    weights = [math.exp((scores[c] - best) / LEVEL_TEMPERATURE[level]) for c in cols]
    return (rng or random).choices(cols, weights=weights)[0]
