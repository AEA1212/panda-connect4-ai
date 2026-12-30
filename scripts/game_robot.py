import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np
import robotic as ry

import config as cfg
import game
from solver.board import EMPTY
from ui import board_view
from robot import scene, sim
from vision import board_reader, localization
from vision.camera import start_cameras


class SimRobot(game.Game):
    """Simulation: the robot's first `lose` discs fall behind the board; the simulated holder discs kept in the slots
    of the localized holder (their physics poses, synced into the model, overlapping it by 0.5 mm block the planning)."""
    lose = 0

    def grasp(self):
        Th = self.C.getFrame(cfg.HOLDER_FRAMES[cfg.ROBOT_COLOR]).getTransform()
        for name, rel in self.disc_rel.items():  # a disc moved by a grasp next to it: back into its slot
            T = Th @ rel
            if name not in self.used and np.linalg.norm(self.C.getFrame(name).getPosition() - T[:3, 3]) > 5e-4:
                localization.set_transform(self.C, name, T)
                sim.teleport(self.bot, self.C, name, self.C.getFrame(name).getPose())
        disc = super().grasp()
        if disc is None:
            print("overlaps in the model:", [(a, b, round(d * 1000, 2)) for a, b, d in self.C.getCollisions(0.0) if d < 0])
        return disc

    def drop(self, disc, col):
        dropped = super().drop(disc, col)
        if dropped and self.lose > 0:
            self.lose -= 1
            sim.fall_behind(self.bot, self.C, disc, col)
            self.log("simulation: the disc falls behind the board", "gray")
        return dropped

    def prepare(self, which, problem=None):
        ready = super().prepare(which, problem)
        if ready and "holder" in which:
            localization.snap_discs(self.C, cfg.ROBOT_COLOR, self.holder_discs(), bot=self.bot)
        return ready


def main():
    parser = argparse.ArgumentParser(description="The robot drops discs into typed columns (game step 3).")
    parser.add_argument("--real", action="store_true", help="use the real robot / cameras instead of the simulation")
    parser.add_argument("--sim-lose", type=int, default=0, metavar="N",
                        help="simulation: the robot's first N discs fall behind the board")
    args = parser.parse_args()

    C = scene.load_scene(real=args.real)
    bot = ry.BotOp(C, useRealRobot=args.real)
    if args.real:
        start_cameras(bot, C)
    view = board_view.BoardView()
    g = (game.Game if args.real else SimRobot)(bot, C, view, args.real)
    g.lose = args.sim_lose
    try:
        if g.setup():
            while view.is_open:
                text = input("column (0-6): ").strip()
                if not (text.isdigit() and int(text) < cfg.COLS):
                    continue
                if not g.robot_move(int(text)):
                    break
                kind, value = g.watch(board_reader.BLACK, cfg.ROBOT_TIMEOUT)
                if kind == "move":
                    g.expected[(g.expected[:, value] != EMPTY).sum(), value] = board_reader.BLACK
                    print(f"disc seen in column {value}")
                elif kind == "none":
                    print("disc not seen in the board")
                elif kind == "other":
                    g.expected = value  # the board as read
                    print("the board changed by more than one disc")
    except EOFError:
        print("no more input")
    bot.home(C)
    view.close()
    del bot


if __name__ == "__main__":
    main()
