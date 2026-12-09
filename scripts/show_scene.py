import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from utils.scene import load_scene

C = load_scene(real="--real" in sys.argv)
C.view(True)
