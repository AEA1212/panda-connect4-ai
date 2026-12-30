import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np
import robotic as ry

import config as cfg
import game
from ui import board_view
from robot import scene
from vision.camera import start_cameras


class MovedMarkers(game.Game):
    """Simulation: markers moved (what the cameras see), put back when the human is asked to move them."""
    moved = {}

    def ask(self, text):
        answered = super().ask(text)
        scene.set_poses(self.C, self.moved, self.bot)
        self.moved = {}
        return answered


def move_markers(C, args):
    """Simulation: the board / holder markers moved by --sim-board / --sim-holder (before BotOp copies C)."""
    moved = {}
    if args.sim_board:
        moved.update(scene.move_markers(C, cfg.BOARD_ARUCO, args.sim_board))
    if args.sim_holder:
        moved.update(scene.move_markers(C, cfg.HOLDER_ARUCO[cfg.ROBOT_COLOR], args.sim_holder))
    return moved


def add_arguments(parser):
    parser.add_argument("--real", action="store_true", help="use the real robot / cameras instead of the simulation")
    parser.add_argument("--sim-board", type=float, nargs=2, metavar=("DX", "DY"),
                        help="simulation: the board markers moved [m] (put back when asked)")
    parser.add_argument("--sim-holder", type=float, nargs=2, metavar=("DX", "DY"),
                        help="simulation: the holder markers moved [m] (put back when asked)")


def main():
    parser = argparse.ArgumentParser(description="Localize the board and the holder (game step 1).")
    add_arguments(parser)
    args = parser.parse_args()

    C = scene.load_scene(real=args.real)
    moved = {} if args.real else move_markers(C, args)
    bot = ry.BotOp(C, useRealRobot=args.real)  # the simulation copies C
    scene.set_poses(C, moved)  # the model keeps them in place: vision has to find what moved
    if args.real:
        start_cameras(bot, C)
    view = board_view.BoardView()
    g = (game.Game if args.real else MovedMarkers)(bot, C, view, args.real)
    g.moved = moved
    if g.setup():
        print(f"board at {np.round(C.getFrame(cfg.BOARD_FRAME).getPosition(), 4)}, "
              f"holder at {np.round(C.getFrame(cfg.HOLDER_FRAMES[cfg.ROBOT_COLOR]).getPosition(), 4)}, "
              f"discs in slots {g.slots}")
    view.wait()
    del bot


if __name__ == "__main__":
    main()
