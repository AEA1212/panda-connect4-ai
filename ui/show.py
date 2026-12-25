import multiprocessing as mp
import queue
import random
import time

import cv2
import numpy as np

from solver.connect4_bitboard import Position
from ui import render

WINDOW = "Connect 4 - robot"
EMPTY, ROBOT, HUMAN = 0, 1, 2  # board cells, as vision.encoding (robot discs black, human discs yellow)


def has_four(board, who) -> bool:
    """who (ROBOT or HUMAN) has four in a row on the board (ROWS x COLS, row 0 = bottom)."""
    b = np.asarray(board) == who
    return bool((b[:, :-3] & b[:, 1:-2] & b[:, 2:-1] & b[:, 3:]).any()  # horizontal
                or (b[:-3] & b[1:-2] & b[2:-1] & b[3:]).any()  # vertical
                or (b[:-3, :-3] & b[1:-2, 1:-2] & b[2:-1, 2:-1] & b[3:, 3:]).any()  # diagonal /
                or (b[3:, :-3] & b[2:-1, 1:-2] & b[1:-2, 2:-1] & b[:-3, 3:]).any())  # diagonal \


def board_problem(board, robot_first: bool) -> str | None:
    """Why the board (ROWS x COLS, row 0 = bottom: EMPTY, ROBOT, HUMAN) is no game position; None if it is one."""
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


def position_of(board, robot_first: bool) -> Position:
    """Position of a board (ROWS x COLS, row 0 = bottom: EMPTY, ROBOT, HUMAN); no move history."""
    board = np.asarray(board)
    p = Position()
    p.num_moves = int((board != EMPTY).sum())
    to_move = 1 + p.num_moves % 2  # player to move: 1 first, 2 second
    for row, col in zip(*np.nonzero(board)):
        bit = p.BOTTOM[col] << int(row)
        p.mask |= bit
        if (1 if (board[row, col] == ROBOT) == robot_first else 2) == to_move:
            p.current_position |= bit
    return p


def board_of(p: Position, robot_first: bool) -> np.ndarray:
    """Board (ROWS x COLS, row 0 = bottom: EMPTY, ROBOT, HUMAN) of a position."""
    first, second = (ROBOT, HUMAN) if robot_first else (HUMAN, ROBOT)
    return np.array([[(EMPTY, first, second)[p.cell(col, row)] for col in range(p.WIDTH)] for row in range(p.HEIGHT)])


class ShowState:
    """What the window shows: the board from the played moves, the solver choice and the log."""

    def __init__(self, level: int, robot_first: bool = True):
        self.level = level
        self.reset(robot_first)

    def reset(self, robot_first: bool) -> None:
        self.robot_first = robot_first
        self.names = ("robot", "human") if robot_first else ("human", "robot")
        self.roles = self.names  # disc colors
        self.p = Position()
        self.sampled = self.last = self.over = None
        self.prompt = None  # question waiting for Enter / space
        self.edit = self.proposed = None  # board being corrected by hand, and the one proposed
        self.logs = [f"new game, level {self.level} ({render.LEVEL_NAMES[self.level]}), "
                     f"{'the robot starts' if robot_first else 'the human starts'}"]

    @property
    def robot_turn(self) -> bool:
        return (self.p.num_moves % 2 == 0) == self.robot_first

    def handle(self, msg: tuple) -> None:
        kind = msg[0]
        if kind == "sampled":
            _, col, scores = msg
            self.sampled = col
            self.logs.append(f"solver: column {col}" + (f"   scores: {render.format_scores(scores)}" if scores else ""))
        elif kind == "played":
            self.played(msg[1])
        elif kind == "log":
            self.logs.append((msg[1], msg[2] if len(msg) > 2 else None))
        elif kind == "reset":
            self.reset(self.robot_first if msg[1] is None else msg[1])
        elif kind == "ask":
            self.prompt = msg[1]
            self.logs.append((msg[1], "orange"))
        elif kind == "edit":
            self.edit, self.proposed = np.array(msg[1]), np.array(msg[1])
            self.logs.append(("fix the board: make the real board a game position (remove extra discs), "
                              "then click its cells here as they are", "orange"))

    def key(self, key: int, replies) -> None:
        """Enter / space: answer the question, or accept the corrected board (if a game position); r: proposed board."""
        if self.prompt is not None and key in (13, 32):
            self.prompt = None
            replies.put(("key",))
        elif self.edit is not None and key in (13, 32):
            problem = board_problem(self.edit, self.robot_first)
            if problem:
                self.logs.append((f"! not possible: {problem}", "red"))
                return
            self.set_board(self.edit)
            replies.put(("board", self.edit.tolist()))
            self.edit = None
        elif self.edit is not None and key == ord("r"):
            self.edit = self.proposed.copy()

    def click(self, x: int, y: int) -> None:
        """Correcting the board: a click turns the cell empty > robot > human > empty."""
        cell = render.cell_at(x, y)
        if self.edit is not None and cell is not None:
            col, row = cell
            self.edit[row, col] = (self.edit[row, col] + 1) % 3

    def set_board(self, board) -> None:
        """The position of a board corrected by hand."""
        self.p = position_of(board, self.robot_first)
        self.sampled = self.last = None
        winner = next((who for who, code in (("robot", ROBOT), ("human", HUMAN)) if has_four(board, code)), None)
        self.over = f"the {winner} wins" if winner else "draw" if self.p.num_moves == self.p.WIDTH * self.p.HEIGHT else None
        self.logs.append((f"board corrected by hand: {self.p.num_moves} discs", "orange"))
        if self.over:
            self.logs.append((f"game over: {self.over}", "green"))

    def played(self, col: int) -> None:
        who = "robot" if self.robot_turn else "human"
        if self.over or not 0 <= col < self.p.WIDTH or self.p.is_col_full(col):
            self.logs.append((f"! ignored move in column {col} ({'game over' if self.over else 'not playable'})", "red"))
            return
        if who == "robot" and self.sampled is not None and col != self.sampled:
            self.logs.append((f"! robot played column {col}, the solver chose {self.sampled}", "red"))
        wins = self.p.is_winning_move(col)
        self.p.play(col)
        self.sampled = None
        self.last = (col, render.column_height(self.p, col) - 1)
        self.logs.append(f"{self.p.num_moves}. {who}: column {col}")
        if wins:
            self.over = f"the {who} wins"
        elif self.p.num_moves == self.p.WIDTH * self.p.HEIGHT:
            self.over = "draw"
        if self.over:
            self.logs.append((f"game over: {self.over}", "green"))

    def status(self) -> str:
        if self.prompt is not None:
            return "Enter / space: try again"
        if self.edit is not None:
            return "fix the board, then Enter"
        if self.over:
            return self.over
        if self.robot_turn:
            return f"robot: moving to column {self.sampled}" if self.sampled is not None else "robot's turn"
        return "waiting for the human move"

    def image(self):
        title = f"Connect 4 | show | level {self.level} ({render.LEVEL_NAMES[self.level]})"
        if self.edit is not None:
            return render.draw(position_of(self.edit, self.robot_first), title, self.status(), self.logs, self.names,
                               self.roles, "click: empty > robot > human | r: reset | Enter: done | q: close")
        return render.draw(self.p, title, self.status(), self.logs, self.names, self.roles, "q: close", self.sampled, self.last)


def _window_loop(messages, replies, level: int, robot_first: bool) -> None:
    state = ShowState(level, robot_first)
    cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(WINDOW, lambda event, x, y, flags, param:
                         state.click(x, y) if event == cv2.EVENT_LBUTTONDOWN else None)
    while True:
        while True:
            try:
                msg = messages.get_nowait()
            except queue.Empty:
                break
            if msg[0] == "close":
                cv2.destroyAllWindows()
                return
            state.handle(msg)
        cv2.imshow(WINDOW, state.image())
        key = cv2.waitKey(30) & 0xFF
        if key in (ord("q"), 27) or render.window_closed(WINDOW):
            break
        if key != 0xFF:
            state.key(key, replies)
    cv2.destroyAllWindows()


class BoardView:
    """Window in its own process: the calls only put messages in a queue and never block the robot program,
    except ask and edit, which wait for the human's answer in the window."""

    def __init__(self, level: int = 3, robot_first: bool = True):
        ctx = mp.get_context("spawn")
        self._messages, self._replies = ctx.Queue(), ctx.Queue()
        self._process = ctx.Process(target=_window_loop, args=(self._messages, self._replies, level, robot_first),
                                    daemon=True)
        self._process.start()

    def _reply(self, kind: str):
        """The window's next answer of this kind; None once the window is closed."""
        while self.is_open:
            try:
                reply = self._replies.get(timeout=0.2)
            except queue.Empty:
                continue
            if reply[0] == kind:
                return reply
        return None

    def ask(self, text: str) -> bool:
        """Show the question and wait for Enter / space in the window; False if the window was closed."""
        self._messages.put(("ask", text))
        return self._reply("key") is not None

    def edit(self, board) -> np.ndarray | None:
        """The human corrects the board (ROWS x COLS, row 0 = bottom: EMPTY, ROBOT, HUMAN) in the window; the
        accepted board (always a game position), None if the window was closed."""
        self._messages.put(("edit", np.asarray(board).tolist()))
        reply = self._reply("board")
        return None if reply is None else np.array(reply[1])

    def sampled(self, col: int, scores: list | None = None) -> None:
        """The solver chose this column (0..6) for the robot; scores: analyze() of the position, for the log."""
        self._messages.put(("sampled", col, scores))

    def played(self, col: int) -> None:
        """Perception saw a new disc in this column (0..6), of the player to move (robot or human)."""
        self._messages.put(("played", col))

    def log(self, text: str, color: str | tuple | None = None) -> None:
        """Message in the log; color: None (default), a name (red, green, blue, orange, gray, black) or a BGR tuple."""
        self._messages.put(("log", text, color))

    def reset(self, robot_first: bool | None = None) -> None:
        """New game (robot_first: None keeps the previous order)."""
        self._messages.put(("reset", robot_first))

    @property
    def is_open(self) -> bool:
        return self._process.is_alive()

    def wait(self) -> None:
        """Until the window is closed."""
        self._process.join()

    def close(self) -> None:
        self._messages.put(("close",))
        self._process.join(timeout=2)


def run_show_demo(level: int, robot_first: bool = True, delay: float = 1.2) -> None:
    """Simulated robot vs human game through BoardView (the human plays level 1 moves)."""
    from solver.connect4_solver import analyze, sample_move  # only the demo needs the solver here

    view = BoardView(level, robot_first)
    p, rng = Position(), random.Random()
    view.log("demo: simulated robot and human")
    robot_turn = robot_first
    while view.is_open and p.num_moves < p.WIDTH * p.HEIGHT:
        if robot_turn:
            col = sample_move(p, level, rng)
            view.sampled(col, analyze(p))
            time.sleep(delay)  # the robot moves the disc
        else:
            time.sleep(delay)  # the human thinks
            col = sample_move(p, 1, rng)
        view.played(col)  # perception
        if p.is_winning_move(col):
            break
        p.play(col)
        robot_turn = not robot_turn
    view.wait()
