import random
import threading

import cv2

from solver.connect4_bitboard import Position
from solver.connect4_solver import analyze, sample_move
from ui import render

WINDOW = "Connect 4 - play"


def copy_position(p: Position) -> Position:
    """Copy for the solver thread (analyze plays and undoes moves on it)."""
    q = Position()
    q.current_position, q.mask, q.num_moves, q.history = p.current_position, p.mask, p.num_moves, list(p.history)
    return q


class PlayGame:
    """State of a human vs solver game; the solver moves are computed in a thread (the window stays responsive)."""

    def __init__(self, level: int, human_first: bool = True, seed: int | None = None):
        self.level, self.human_first = level, human_first
        self.rng = random.Random(seed)
        self.names = ("you", "solver") if human_first else ("solver", "you")
        self.roles = ("human", "robot") if human_first else ("robot", "human")  # disc colors
        self.reset()

    def reset(self) -> None:
        self.p = Position()
        self.logs = [f"new game, level {self.level} ({render.LEVEL_NAMES[self.level]}), "
                     f"{'you start' if self.human_first else 'the solver starts'}"]
        self.last = self.over = None
        self._job = None  # running solver thread and its result (dropped by a reset)

    @property
    def human_turn(self) -> bool:
        return (self.p.num_moves % 2 == 0) == self.human_first

    def _play(self, col: int, who: str, note: str = "") -> None:
        wins = self.p.is_winning_move(col)
        self.p.play(col)
        self.last = (col, render.column_height(self.p, col) - 1)
        self.logs.append(f"{self.p.num_moves}. {who}: column {col}{note}")
        if wins:
            self.over = "you win!" if who == "you" else "the solver wins"
        elif self.p.num_moves == self.p.WIDTH * self.p.HEIGHT:
            self.over = "draw"
        if self.over:
            self.logs.append((f"game over: {self.over}", "green"))

    def click(self, col: int) -> bool:
        """Human move in the column, if it is their turn and the column is not full."""
        if self.over or not self.human_turn or self.p.is_col_full(col):
            return False
        self._play(col, "you")
        return True

    def _think(self, p: Position, job: dict) -> None:
        scores = analyze(p)  # for the log (the shared table makes the sample_move below cheap)
        job["result"] = sample_move(p, self.level, self.rng), scores

    def poll(self) -> None:
        """Start the solver when it is its turn, and play its move once computed."""
        if self.over or self.human_turn:
            return
        if self._job is None:
            self._job = {"result": None}
            threading.Thread(target=self._think, args=(copy_position(self.p), self._job), daemon=True).start()
        elif self._job["result"] is not None:
            col, scores = self._job["result"]
            self._job = None
            self._play(col, "solver", f"   scores: {render.format_scores(scores)}")

    def status(self) -> str:
        if self.over:
            return f"{self.over}  (r: new game)"
        return "your turn: click a column" if self.human_turn else "the solver is thinking..."

    def image(self, hover: int | None = None):
        title = f"Connect 4 | play | level {self.level} ({render.LEVEL_NAMES[self.level]})"
        return render.draw(self.p, title, self.status(), self.logs, self.names, self.roles, "click a column | r: new game | q: quit",
                           None, self.last, hover if self.human_turn and not self.over else None)


def run_play(level: int, human_first: bool = True) -> None:
    game = PlayGame(level, human_first)
    hover = [None]

    def on_mouse(event, x, y, flags, param):
        hover[0] = render.column_at(x, y)
        if event == cv2.EVENT_LBUTTONDOWN and hover[0] is not None:
            game.click(hover[0])

    cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(WINDOW, on_mouse)
    while True:
        game.poll()
        cv2.imshow(WINDOW, game.image(hover[0]))
        key = cv2.waitKey(30) & 0xFF
        if key in (ord("q"), 27) or render.window_closed(WINDOW):
            break
        if key == ord("r"):
            game.reset()
    cv2.destroyAllWindows()
