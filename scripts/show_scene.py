from pathlib import Path

import robotic as ry

ROOT = Path(__file__).resolve().parents[1]

C = ry.Config()
C.addFile(str(ROOT / "calibration/scenes/single_right/scene_calib.yml"))
C.view(True)
