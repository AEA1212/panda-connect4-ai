import multiprocessing as mp
import queue
import random
import time

import cv2

from solver.connect4_bitboard import Position
from ui import render

WINDOW = "Connect 4 - robot"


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
        if self.over:
            return self.over
        if self.robot_turn:
            return f"robot: moving to column {self.sampled}" if self.sampled is not None else "robot's turn"
        return "waiting for the human move"

    def image(self):
        title = f"Connect 4 | show | level {self.level} ({render.LEVEL_NAMES[self.level]})"
        return render.draw(self.p, title, self.status(), self.logs, self.names, self.roles, "q: close", self.sampled, self.last)


def _window_loop(messages, level: int, robot_first: bool) -> None:
    state = ShowState(level, robot_first)
    cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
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
    cv2.destroyAllWindows()


class BoardView:
    """Window in its own process: the calls only put messages in a queue, they never block the robot program."""

    def __init__(self, level: int = 3, robot_first: bool = True):
        ctx = mp.get_context("spawn")
        self._messages = ctx.Queue()
        self._process = ctx.Process(target=_window_loop, args=(self._messages, level, robot_first), daemon=True)
        self._process.start()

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
