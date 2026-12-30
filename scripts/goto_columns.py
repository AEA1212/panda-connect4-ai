import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import robotic as ry

from utils import board_params as bp
from utils import connect4_helper as c4
from utils.scene import load_scene

REAL = "--real" in sys.argv

C = load_scene(real=REAL)
q_home = C.getJointState()

bot = ry.BotOp(C, useRealRobot=REAL)
bot.home(C)

# close the gripper
c4.close_gripper(bot, C, None)

board_axis = C.getFrame(bp.BOARD_FRAME).getRotationMatrix()[:, 1]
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

    paths = c4.goto_column(C, i, grasp_axis=board_axis)  # (up, over, down)
    if paths is None:
        print("  no collision-free path, skipped")
        continue

    for path in paths:
        c4.execute(bot, C, path)

bot.moveTo(q_home, timeCost=2.0)
bot.wait(C, forKeyPressed=False)
del bot
