import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # repo root, so `utils` imports without installing anything

import robotic as ry

from utils import ROOT
from utils import board_params as bp
from utils import connect4_helper as c4

SCENE = ROOT / "calibration/scenes/single_right/scene_calib.yml"

C = ry.Config()
C.addFile(str(SCENE))
q_home = C.getJointState()

bot = ry.BotOp(C, useRealRobot="--real" in sys.argv)
bot.home(C)

for i in range(bp.COLS):
    while True:
        bot.sync(C, 0.1)
        key = bot.getKeyPressed()
        if key == 13 or key == ord(' '):
            break
        if key == ord('q'):
            bot.moveTo(q_home, timeCost=2.0)
            bot.wait(C, forKeyPressed=False)
            del bot
            exit(0)

    paths = c4.goto_column(C, i)  # (up, over, down)
    if paths is None:
        print("  no collision-free path, skipped")
        continue

    for path in paths:
        c4.execute(bot, C, path)

bot.moveTo(q_home, timeCost=2.0)
bot.wait(C, forKeyPressed=False)
del bot
