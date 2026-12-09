import robotic as ry

from utils import ROOT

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
    return C
