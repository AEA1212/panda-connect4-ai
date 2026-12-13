import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import robotic as ry

from utils import connect4_helper as c4
from utils.scene import load_scene

HEIGHT = - 0.01
X, Y = 0.30, 0.0

REAL = "--real" in sys.argv

C = load_scene(real=REAL)
q_home = C.getJointState()

bot = ry.BotOp(C, useRealRobot=REAL)
bot.home(C)

table = C.getFrame("table")
table_top = table.getPosition()[2] + table.getSize()[2] / 2
print(table.getSize())
q = c4.ik_vertical(C, [X, Y, table_top + HEIGHT + c4.FINGER_PAD_Z])

path = c4.motion(C, q, vertical=(0.7, 1.0))
if path is None:
    sys.exit("no collision-free path")

c4.execute(bot, C, path)

bot.wait(C, forKeyPressed=True, forTimeToEnd=False)

bot.moveTo(q_home, timeCost=2.0)
bot.wait(C, forKeyPressed=False)
del bot
