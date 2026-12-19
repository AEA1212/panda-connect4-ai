import ctypes
from pathlib import Path

from solver.connect4_bitboard import Position

# native build (make) if there is one, else the portable build (make portable, committed)
_NATIVE = Path(__file__).parent / "libsolver_native.so"
_LIB = ctypes.CDLL(str(_NATIVE if _NATIVE.exists() else Path(__file__).parent / "libsolver.so"))
_LIB.c4_solve.argtypes = [ctypes.c_uint64, ctypes.c_uint64, ctypes.c_int, ctypes.POINTER(ctypes.c_uint64)]
_LIB.c4_solve.restype = ctypes.c_int
_LIB.c4_reset.argtypes = []
_LIB.c4_reset.restype = None

# center columns first (to choose between equal scores)
COLUMN_ORDER = [Position.WIDTH // 2 + (1 - 2 * (i % 2)) * (i + 1) // 2 for i in range(Position.WIDTH)]


def solve(p: Position) -> int:
    """Score of the position for the player to move (the table is kept for the next searches)."""
    played = ctypes.c_uint64(0)
    score = _LIB.c4_solve(p.current_position, p.mask, p.num_moves, ctypes.byref(played))
    p.num_played += played.value  # visited positions, counted as the Python solvers do (for benchmarking)
    return score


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
