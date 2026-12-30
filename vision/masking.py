from dataclasses import dataclass

import cv2
import numpy as np

import config as cfg
from vision.camera import SIDE_CAMERAS, Camera, get_image
from vision.localization import detect_markers, marker_center, marker_frames

PX_PER_M = 1000  # crop scale: 1 px = 1 mm
PATCH = 32  # patch side [px]
MARGIN = 0.01  # crop margin around the cells / slots [m]
MASK = 0.5  # mask size relative to the hole / disc: keeps out the colours around (e.g. the disc below a hole)
MAX_OFFSET = 40  # [px] a detection further from its model projection is a wrong id

# markers seen small and skewed: accept more bit errors (and search upscaled images)
_params = cv2.aruco.DetectorParameters()
_params.errorCorrectionRate = 1.0
DETECTOR = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, cfg.ARUCO_DICT)), _params)


@dataclass
class View:
    name: str
    rgb: np.ndarray
    cam: Camera
    markers: dict  # {id: corners}


def capture(bot, C, real, cameras=SIDE_CAMERAS):
    """Image, camera and detected markers of each camera (C must be synced)."""
    views = []
    for name in cameras:
        rgb, cam = get_image(bot, C, name, real)
        views.append(View(name, rgb, cam, detect_markers(rgb, DETECTOR, scales=(1, 2, 3))))
    return views


def skew(C, view, ids):
    """Angle [deg] between the line of sight and the normal of the seen markers ids (0: head-on)."""
    frames = [marker_frames(C)[i] for i in ids if i in view.markers]
    d = view.cam.position - np.mean([f.getPosition() for f in frames], axis=0)
    n = frames[0].getRotationMatrix()[:, 2]
    return float(np.degrees(np.arccos(abs(d @ n) / np.linalg.norm(d))))


def best_view(C, views, ids):
    """The view with the least skew among those seeing >= 2 of the markers ids, None if none."""
    seeing = [v for v in views if sum(i in v.markers for i in ids) >= 2]
    return min(seeing, key=lambda v: skew(C, v, ids), default=None)


def warp(C, view, ids, corner, ex, ey, size):
    """RGBA crop of the plane points corner + u ex + v ey (world) at the crop pixels (u, v).

    The model projection is corrected by the markers ids: 2 seen: shift, turn, scale; 3: affine;
    4: perspective. None with fewer than 2.
    """
    frames = marker_frames(C)
    model, seen = [], []
    for i in ids:
        if i in view.markers:
            m = view.cam.project([frames[i].getPosition()])[0]
            s = marker_center(view.markers[i])
            if np.linalg.norm(s - m) < MAX_OFFSET:
                model.append(m)
                seen.append(s)
    if len(seen) < 2:
        return None
    src, dst = np.float32(model), np.float32(seen)
    if len(seen) >= 4:
        H = cv2.findHomography(src, dst)[0]
    elif len(seen) == 3:
        H = np.vstack([cv2.getAffineTransform(src, dst), [0, 0, 1]])
    else:
        H = np.vstack([cv2.estimateAffinePartial2D(src, dst)[0], [0, 0, 1]])

    w, h = size
    u, v = np.meshgrid(np.arange(w), np.arange(h))
    px = view.cam.project((corner + u[..., None] * ex + v[..., None] * ey).reshape(-1, 3))
    px = cv2.perspectiveTransform(px.reshape(-1, 1, 2), H).reshape(h, w, 2).astype(np.float32)
    rgba = cv2.cvtColor(view.rgb, cv2.COLOR_RGB2RGBA)
    return cv2.remap(rgba, px[..., 0], px[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)


def crop_board(C, view):
    """Board face seen by the camera (grid + MARGIN at the disc face) and its side, "front" or "back".

    From the back it is mirrored (column 0 on the right): see flip_back. Crop None with < 2 face markers.
    """
    T = C.getFrame(cfg.GRID_FRAME).getTransform()
    R, p = T[:3, :3], T[:3, 3]
    side = "front" if (view.cam.position - p) @ R[:, 1] < 0 else "back"
    s = 1 if side == "front" else -1  # from the back the grid x points left
    w = round((cfg.COLS * cfg.COL_PITCH + 2 * MARGIN) * PX_PER_M)
    h = round((cfg.GRID_H + 2 * MARGIN) * PX_PER_M)
    x0, z1 = cfg.column_x(0) - cfg.COL_PITCH / 2 - MARGIN, cfg.GRID_TOP + MARGIN  # top left (grid frame)
    if side == "back":
        x0 += (w - 1) / PX_PER_M  # top right
    corner = p + R @ [x0, cfg.COL_Y0 - s * cfg.DISC_T / 2, z1]
    ids = cfg.BOARD_FRONT_IDS if side == "front" else cfg.BOARD_BACK_IDS
    return warp(C, view, ids, corner, s * R[:, 0] / PX_PER_M, -R[:, 2] / PX_PER_M, (w, h)), side


def flip_back(crop, side):
    """The board crop as seen from the front: a back crop mirrored."""
    return crop[:, ::-1] if side == "back" else crop


def crop_holder(C, view, color):
    """Top view of the slots of the color holder (holder x right) at the height of the disc tops.

    None with < 2 holder markers.
    """
    T = C.getFrame(cfg.HOLDER_FRAMES[color]).getTransform()
    R, p = T[:3, :3], T[:3, 3]
    w = round((cfg.DISCS_PER_ROW * cfg.DISC_PITCH + 2 * MARGIN) * PX_PER_M)
    h = round((cfg.DISC_ROW_PITCH + cfg.DISC_D + 2 * MARGIN) * PX_PER_M)
    x0, y1 = cfg.DISC_X0 - cfg.DISC_PITCH / 2 - MARGIN, cfg.DISC_Y0 + cfg.DISC_D / 2 + MARGIN  # top left (holder frame)
    corner = p + R @ [x0, y1, cfg.DISC_REST_Z + cfg.DISC_D / 2]
    return warp(C, view, cfg.HOLDER_ARUCO[color], corner, R[:, 0] / PX_PER_M, -R[:, 1] / PX_PER_M, (w, h))


def patches(crop, centres, mask):
    """RGBA patches around the crop pixels centres, 0 outside mask; visible: the mask inside the image."""
    out, visible = [], []
    for u, v in centres:
        u0, v0 = int(u + 0.5) - PATCH // 2, int(v + 0.5) - PATCH // 2
        p = crop[v0:v0 + PATCH, u0:u0 + PATCH] * mask[..., None]
        out.append(p)
        visible.append(bool((p[..., 3][mask] == 255).all()))
    return np.array(out, np.uint8), np.array(visible)


def mask_board(crop):
    """One RGBA patch per cell of a front view crop (flip_back), alpha 0 outside the hole.

    Returns cells (ROWS x COLS x PATCH x PATCH x 4, row 0 = bottom) and visible (ROWS x COLS bool).
    """
    x0, z1 = cfg.column_x(0) - cfg.COL_PITCH / 2 - MARGIN, cfg.GRID_TOP + MARGIN  # top left (grid frame)
    centres = [((cfg.column_x(col) - x0) * PX_PER_M, (z1 - cfg.row_z(row)) * PX_PER_M)
               for row in range(cfg.ROWS) for col in range(cfg.COLS)]
    r = np.arange(PATCH) - (PATCH - 1) / 2
    hole = np.hypot(*np.meshgrid(r, r)) <= MASK * cfg.HOLE_D / 2 * PX_PER_M
    cells, visible = patches(crop, centres, hole)
    return cells.reshape(cfg.ROWS, cfg.COLS, PATCH, PATCH, 4), visible.reshape(cfg.ROWS, cfg.COLS)


def mask_holder(crop):
    """One RGBA patch per slot of a holder crop, alpha 0 outside the disc (from above: thickness x diameter).

    Returns slots (N_DISCS x PATCH x PATCH x 4, numbered as holder_slot) and visible (N_DISCS bool).
    """
    x0, y1 = cfg.DISC_X0 - cfg.DISC_PITCH / 2 - MARGIN, cfg.DISC_Y0 + cfg.DISC_D / 2 + MARGIN  # top left (holder frame)
    centres = []
    for k in range(cfg.N_DISCS):
        row, i = divmod(k, cfg.DISCS_PER_ROW)
        centres.append(((cfg.DISC_X0 + i * cfg.DISC_PITCH - x0) * PX_PER_M,
                        (y1 - cfg.DISC_Y0 + row * cfg.DISC_ROW_PITCH) * PX_PER_M))
    r = np.arange(PATCH) - (PATCH - 1) / 2
    dx, dy = np.meshgrid(r, r)
    disc = (abs(dx) <= MASK * cfg.DISC_T / 2 * PX_PER_M) & (abs(dy) <= MASK * cfg.DISC_D / 2 * PX_PER_M)
    return patches(crop, centres, disc)
