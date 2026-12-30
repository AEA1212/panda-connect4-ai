import numpy as np

from solver.position_bitboard import Position

EMPTY, ROBOT, HUMAN = 0, 1, 2  # board cells, as vision.board_reader (robot discs black, human discs orange)


def disc_bits(board, who) -> int:
    """Bitboard (cells as in Position) of the discs of who (ROBOT or HUMAN)."""
    return sum(1 << int(col) * (Position.HEIGHT + 1) + int(row) for row, col in np.argwhere(np.asarray(board) == who))


def has_four(board, who) -> bool:
    """who (ROBOT or HUMAN) has four in a row on the board."""
    return Position.has_four(disc_bits(board, who))


def board_problem(board, robot_first: bool) -> str | None:
    """Why the board is no game position; None if it is one."""
    board = np.asarray(board)
    if ((board[1:] != EMPTY) & (board[:-1] == EMPTY)).any():
        return "a disc above an empty cell"
    robot, human = int((board == ROBOT).sum()), int((board == HUMAN).sum())
    first, second = (robot, human) if robot_first else (human, robot)
    if first - second not in (0, 1):
        return f"{robot} robot and {human} human discs, but the {'robot' if robot_first else 'human'} starts"
    if has_four(board, ROBOT) and has_four(board, HUMAN):
        return "four in a row for both"
    return None


def array_to_position(board, robot_first: bool) -> Position:
    """Position of a board; no move history."""
    robot, human = disc_bits(board, ROBOT), disc_bits(board, HUMAN)
    p = Position()
    p.mask = robot | human
    p.num_moves = p.mask.bit_count()
    robot_to_move = (p.num_moves % 2 == 0) == robot_first
    p.current_position = robot if robot_to_move else human
    return p


def position_to_array(p: Position, robot_first: bool) -> np.ndarray:
    """Board of a position."""
    first, second = (ROBOT, HUMAN) if robot_first else (HUMAN, ROBOT)
    return np.array([[(EMPTY, first, second)[p.cell(col, row)] for col in range(p.WIDTH)] for row in range(p.HEIGHT)])
