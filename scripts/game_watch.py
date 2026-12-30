import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import robotic as ry

import config as cfg
import game
from solver import solver
from ui import board_view
from ui.render import column_height
from robot import connect4_helper as c4
from robot import scene
from vision import board_reader
from vision.camera import start_cameras

NAMES = {board_reader.BLACK: "black", board_reader.ORANGE: "orange"}


def typed_columns(p):
    """Columns typed in the terminal (0..6; several: discs at once), if they fit in the board."""
    while True:
        cols = input("column (0-6; several: discs at once): ").replace(",", " ").split()
        if cols and all(c.isdigit() and int(c) < cfg.COLS for c in cols):
            cols = [int(c) for c in cols]
            if all(column_height(p, c) + cols.count(c) <= cfg.ROWS for c in cols):
                return cols


class TypedDiscs(game.Game):
    """Simulation: the discs of a move typed in the terminal (auto: an easy solver move) teleported into the board;
    after a correction by hand, the discs the corrected board does not have are taken out."""
    auto = False

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        for name in self.C.getFrameNames():  # their physics poses may rest in the table: no part in the planning
            if name.startswith("disc_orange"):
                self.C.getFrame(name).setContact(0)

    def put_discs(self, color):
        cols = [solver.sample_move(self.p, 1, self.rng)] if self.auto else typed_columns(self.p)
        heights = [column_height(self.p, c) for c in range(cfg.COLS)]
        for col in cols:
            name = scene.spare_disc(self.C, NAMES[color])
            scene.drop_in(self.bot, self.C, name, col, heights[col])
            self.C.getFrame(name).setContact(0)  # its physics pose may rest in the board: no part in the planning
            heights[col] += 1

    def human_turn(self):
        self.put_discs(board_reader.ORANGE)
        return super().human_turn()

    def correct(self, board):
        board = super().correct(board)
        for name in scene.take_out(self.bot, self.C, board) if board is not None else []:
            self.log(f"simulation: {name} taken out of the board", "gray")
        return board


def main():
    parser = argparse.ArgumentParser(description="Watch the board for one new disc per move (game step 2).")
    parser.add_argument("--real", action="store_true", help="use the real robot / cameras instead of the simulation")
    parser.add_argument("--first", choices=("human", "robot"), default="human", help="who starts (default human)")
    args = parser.parse_args()

    C = scene.load_scene(real=args.real)
    if not args.real:
        scene.add_human_discs(C)
    bot = ry.BotOp(C, useRealRobot=args.real)
    if args.real:
        start_cameras(bot, C)
    view = board_view.BoardView(robot_first=args.first == "robot")
    g = (game.Game if args.real else TypedDiscs)(bot, C, view, args.real, args.first == "robot")
    bot.home(C)
    c4.settle(bot, C, 2.0)
    try:
        if g.prepare(("board",)):
            while True:
                robot_turn = (g.p.num_moves % 2 == 0) == g.robot_first
                color = board_reader.BLACK if robot_turn else board_reader.ORANGE
                print(f"{NAMES[color]}'s move")
                if not args.real:
                    g.put_discs(color)
                result = g.apply(g.watch(color), robot_turn)
                print(g.p)
                if result:
                    print(result)
                    break
    except EOFError:
        print("no more input")
    view.wait()
    del bot


if __name__ == "__main__":  # not when the window process (spawn) imports this module
    main()
