import robotic as ry

import config as cfg
from robot import ROOT
from robot import connect4_helper as c4

SCENE = {"sim": ROOT / "calibration/scenes/single_right/scene_calib.yml",
         "real": ROOT / "calibration/scenes/single_right/scene_real.yml"}   # lab computer's calibration + our board


def load_scene(real=False) -> ry.Config:
    C = ry.Config()
    C.addFile(str(SCENE["real" if real else "sim"]))
    # Remove the lab scene's example objects ( like assig. 3)
    frame_names = C.getFrameNames()
    for name in ["cube", "ar1", "obj"]:
        if name in frame_names:
            C.delFrame(C.getFrame(name))
    if not real:  # the model's gripper starts fully open (80 mm): start at the standard opening instead
        C.getFrame(c4.FINGER).setJointState([c4.OPEN_WIDTH / 2])
    if real:  # the real table top is higher than calibrated
        for name in [cfg.BOARD_FRAME, *cfg.HOLDER_FRAMES.values()] + [n for n in frame_names if n.startswith("disc_")]:
            f = C.getFrame(name)
            f.setPosition(f.getPosition() + [0, 0, cfg.TABLE_Z])
    return C
