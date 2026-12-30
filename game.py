"""
  python game.py -d 2 --first robot
"""
import argparse
import random
import time

import cv2
import numpy as np
import robotic as ry

import config as cfg
from solver import solver
from solver.board import EMPTY, HUMAN, ROBOT, array_to_position, has_four, position_to_array
from solver.position_bitboard import Position
from ui import board_view
from robot import connect4_helper as c4
from robot.scene import load_scene
from vision import board_reader, localization
from vision.camera import start_cameras


def new_disc(state, visible, expected, color):
    """Column of the one new disc of color on the lowest free cell of a column, the other visible cells as
    expected; else None."""
    diff = (state != expected) & visible
    if diff.sum() != 1:
        return None
    row, col = np.argwhere(diff)[0]
    lowest = row == 0 or expected[row - 1, col] != EMPTY
    return int(col) if state[row, col] == color and expected[row, col] == EMPTY and lowest else None


class Game:
    def __init__(self, bot, C, view, real, robot_first=False, difficulty=3):
        self.bot, self.C, self.view, self.real = bot, C, view, real
        self.robot_first, self.difficulty = robot_first, difficulty
        self.rng = random.Random()
        self.disc_rel = localization.disc_offsets(C, cfg.ROBOT_COLOR)  # nominal: before localizing
        self.slots, self.used = [], set()  # holder slots with a disc, holder discs taken
        self.p = Position()
        self.expected = position_to_array(self.p, robot_first)

    # logging
    def log(self, text, color=None):
        print(text)
        self.view.log(text, color)

    def ask(self, text):
        """The question in the window until Enter; False if the window was closed."""
        print(text)
        return self.view.ask(f"{text}, then press Enter")

    # board and holder
    def holder_discs(self):
        """{disc frame: offset in the holder} of the holder discs not taken."""
        return {n: rel for n, rel in self.disc_rel.items() if n not in self.used}

    def fit(self, which, seen):
        """The board or the holder (with its discs) moved to the markers seen; False with fewer than 2."""
        if which == "board":
            return localization.localize_board(self.C, seen) is not None
        else:
            return localization.localize_holder(self.C, cfg.ROBOT_COLOR, seen, self.holder_discs()) is not None

    def localize(self, which):
        """Poses of which ("holder", "board") from the wrist camera: a look from where it is, then from above each
        (no path there: not seen); the ones not localized. Above the holder its discs are read."""
        ids = {"board": list(cfg.BOARD_BASE_IDS), "holder": list(cfg.HOLDER_ARUCO[cfg.ROBOT_COLOR])}
        collect = lambda ids: localization.collect(self.bot, self.C, ids, self.real)
        seen = collect(sum((ids[w] for w in which), []))
        ok = {w: self.fit(w, seen) for w in which}
        for w in which:
            ok[w] = localization.look_above(self.bot, self.C, ids[w]) and (self.fit(w, collect(ids[w])) or ok[w])
            if w == "holder" and ok[w]:
                self.slots = board_reader.read_holder(self.bot, self.C, self.real, cfg.ROBOT_COLOR)
                for k in self.slots:  # refilled slots: their discs back in the planning
                    self.used.discard(f"disc_{cfg.ROBOT_COLOR}_{k}")
                    self.C.getFrame(f"disc_{cfg.ROBOT_COLOR}_{k}").setContact(1)
                localization.snap_discs(self.C, cfg.ROBOT_COLOR, self.holder_discs())
        cv2.destroyAllWindows()
        return [w for w in which if not ok[w]]

    def prepare(self, which, problem=None):
        """Localize which ("holder", "board") until seen and in reach, asking the human to fix the problem (given or
        found) first; False if the window was closed."""
        while True:
            if problem is not None and not self.ask(problem):
                return False
            missing = self.localize(which)
            self.bot.home(self.C)
            slots = self.slots if "holder" in which else ()
            far = None if missing else c4.out_of_reach(self.C, cfg.ROBOT_COLOR, slots, "board" in which)
            if missing:
                problem = f"{' and '.join(missing)} not seen by the wrist camera (or too far): move it closer"
            elif "holder" in which and not self.slots:
                problem = "no disc in the holder: fill it"
            elif far is not None:
                problem = f"{far} out of the arm's reach: move it closer"
            else:
                return True

    def setup(self):
        """Home, the holder and the board localized; False if the window was closed."""
        c4.start(self.bot, self.C)
        c4.close_gripper(self.bot, self.C)
        c4.settle(self.bot, self.C, 2.0)
        self.log("localizing board and holder (wrist camera)")
        if not self.prepare(("holder", "board")):
            return False
        self.log(f"holder: {len(self.slots)} discs")
        return True

    # encode the state of the board
    def watch(self, color, timeout=None):
        """What changed in the board once enough reads agree: ("move", col) one new disc of color, ("other", board)
        any other change (the board as read), ("none", None) nothing within timeout [s], ("closed", None) the
        window was closed."""
        last, count, unseen, t0 = None, 0, 0, time.time()
        while self.view.is_open:
            read = board_reader.read_board(self.bot, self.C, self.real)
            if read is None:
                unseen += 1
                if unseen >= cfg.UNSEEN:
                    if not self.ask("the side cameras do not see the board: clear their view"):
                        break
                    unseen, t0 = 0, time.time()
                continue
            unseen = 0
            state, visible = read
            if not ((state != self.expected) & visible).any():
                outcome = ("none",)
            else:
                col = new_disc(state, visible, self.expected, color)
                seen = np.where(visible, state, self.expected)
                outcome = ("move", col) if col is not None else ("other",) + tuple(seen.ravel().tolist())
            count = count + 1 if outcome == last else 1
            last = outcome
            if outcome[0] == "move" and count >= cfg.STABLE:
                return outcome
            if outcome[0] == "other" and count >= cfg.STABLE_OTHER:
                return "other", np.array(outcome[1:]).reshape(cfg.ROWS, cfg.COLS)
            if outcome[0] == "none" and timeout is not None and time.time() - t0 > timeout:
                return "none", None
        return "closed", None

    # motion planning
    def grasp(self):
        """Grasp the first holder disc with a path; its frame name, None if there is none."""
        c4.open_gripper(self.bot, self.C)
        axis = cfg.holder_axis(self.C, cfg.ROBOT_COLOR)
        for k in list(self.slots):
            paths = c4.grasp_disc(self.C, cfg.holder_slot(self.C, cfg.ROBOT_COLOR, k), axis=axis)
            if paths is not None:
                disc = f"disc_{cfg.ROBOT_COLOR}_{k}"
                self.slots.remove(k)
                self.used.add(disc)
                c4.execute_all(self.bot, self.C, paths)
                c4.close_gripper(self.bot, self.C, disc)
                return disc
        return None

    def drop(self, disc, col):
        """The held disc into column col, then home; False (still holding it) if there is no path."""
        paths = c4.goto_column(self.C, col, disc, grasp_axis=cfg.holder_axis(self.C, cfg.ROBOT_COLOR))
        if paths is None:
            return False
        c4.execute_all(self.bot, self.C, paths)
        c4.open_gripper(self.bot, self.C, disc)
        self.C.getFrame(disc).setContact(0)  # no part in the planning any more: the cameras track the board
        self.bot.home(self.C)
        return True

    def robot_move(self, col):
        """A holder disc into column col, asking the human to move the holder or the board when there is no path;
        False if the window was closed."""
        disc = None
        while disc is None:
            if not self.slots and not self.prepare(("holder",), "no disc left in the holder: fill it"):
                return False
            disc = self.grasp()
            if disc is None and not self.prepare(("holder",), "no path to grasp a holder disc: move the holder"):
                return False
        while not self.drop(disc, col):
            self.bot.home(self.C)
            if not self.prepare(("board",), f"no path to column {col} of the board: move the board"):
                return False
        return True

    def robot_turn(self):
        """The solver's column played by the robot, again while its disc is not seen; the outcome of watch."""
        scores = solver.analyze(self.p)
        col = solver.sample_move(self.p, self.difficulty, self.rng)
        self.view.sampled(col, scores)
        print(f"solver: column {col}")
        for _ in range(cfg.ROBOT_TRIES):
            if not self.robot_move(col):
                return "closed", None
            outcome = self.watch(board_reader.BLACK, cfg.ROBOT_TIMEOUT)
            if outcome[0] != "none":
                return outcome
            self.log(f"the robot's disc is not seen in the board: column {col} again", "orange")
        return "other", self.expected

    def human_turn(self):
        return self.watch(board_reader.ORANGE)

    def correct(self, board):
        """The board corrected by hand in the window becomes the position; None if the window was closed."""
        board = self.view.edit(board)
        if board is not None:
            self.p = array_to_position(board, self.robot_first)
        return board

    def apply(self, outcome, robot_turn):
        """The position after a turn (one new disc, or the board corrected by hand); the result if the game ends."""
        kind, value = outcome
        if kind == "closed":
            return "window closed"
        if kind == "move":
            print(f"{self.p.num_moves + 1}. {'robot' if robot_turn else 'human'}: column {value}")
            self.view.played(value)
            winner = ("robot" if robot_turn else "human") if self.p.is_winning_move(value) else None
            self.p.play(value)
        else:
            self.log("the board does not show one new disc: fix it by hand in the window", "orange")
            board = self.correct(value)
            if board is None:
                return "window closed"
            colors = (("robot", ROBOT), ("human", HUMAN))
            winner = next((w for w, c in colors if has_four(board, c)), None)
        self.expected = position_to_array(self.p, self.robot_first)
        if winner:
            return f"the {winner} wins"
        return "draw" if self.p.num_moves == cfg.ROWS * cfg.COLS else None

    def play(self):
        """The game until the end; the result."""
        if not self.setup():
            return "window closed"
        read = board_reader.read_board(self.bot, self.C, self.real)
        while read is None or (read[0][read[1]] != EMPTY).any():
            if not self.ask("the board is not empty (or not seen by the side cameras): clear it"):
                return "window closed"
            read = board_reader.read_board(self.bot, self.C, self.real)
        while True:
            robot_turn = (self.p.num_moves % 2 == 0) == self.robot_first
            result = self.apply(self.robot_turn() if robot_turn else self.human_turn(), robot_turn)
            if result:
                return result


def main():
    parser = argparse.ArgumentParser(description="Play Connect Four against the Panda (real robot).")
    parser.add_argument("-d", "--difficulty", type=int, choices=(1, 2, 3), default=3,
                        help="1 easy, 2 middle, 3 perfect (default 3)")
    parser.add_argument("--first", choices=("human", "robot"), default="human", help="who starts (default human)")
    args = parser.parse_args()

    C = load_scene(real=True)
    bot = ry.BotOp(C, useRealRobot=True)
    start_cameras(bot, C)
    view = board_view.BoardView(args.difficulty, robot_first=args.first == "robot")
    game = Game(bot, C, view, True, args.first == "robot", args.difficulty)
    try:
        print(game.play())
    finally:
        bot.home(C)
    view.wait()
    del bot


if __name__ == "__main__":
    main()
