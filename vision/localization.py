import time

import cv2
import numpy as np

from utils import board_params as bp
from utils import connect4_helper as c4
from vision.camera import WRIST_CAMERA, get_image

SIM_BLACK = 0.75  # the simulation renders the aruco_id quads with a white margin

DETECTOR = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, bp.ARUCO_DICT)),
                                   cv2.aruco.DetectorParameters())


def detect_markers(rgb, detector=DETECTOR, scales=(1,)):
    """Detected ArUco markers: {id: corners (4 x 2: TL TR BR BL)}.

    scales: also search the image upscaled by these factors (finds more small markers)
    """
    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    out = {}
    for s in scales:
        img = bgr if s == 1 else cv2.resize(bgr, None, fx=s, fy=s, interpolation=cv2.INTER_CUBIC)
        corners, ids, _ = detector.detectMarkers(img)
        if ids is not None:
            for c, i in zip(corners, ids.flatten()):
                out.setdefault(int(i), (c.reshape(4, 2).astype(np.float64) + 0.5) / s - 0.5)  # back to scale 1
    return out


def marker_center(corners):
    """Image of the marker centre: crossing of the diagonals TL-BR and TR-BL (exact under perspective)."""
    hom = lambda p: np.array([p[0], p[1], 1.0])
    x = np.cross(np.cross(hom(corners[0]), hom(corners[2])), np.cross(hom(corners[1]), hom(corners[3])))
    return x[:2] / x[2]


def show_markers(window, rgb, markers, points=()):
    """Show the image with the markers (see draw_markers); the key pressed (0xFF: none)."""
    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)

    if markers:
        corners = [c.reshape(1, 4, 2).astype(np.float32) for c in markers.values()]
        cv2.aruco.drawDetectedMarkers(bgr, corners, np.array(list(markers), np.int32).reshape(-1, 1))

    for p in points:
        cv2.drawMarker(bgr, tuple(int(v) for v in p), (0, 0, 255), cv2.MARKER_CROSS, 20, 2)

    cv2.imshow(window, bgr)
    return cv2.waitKey(1) & 0xFF


def marker_frames(C):
    """{aruco id: frame} of the scene model"""
    out = {}
    for f in C.getFrames():
        i = f.getAttributes().get("aruco_id")
        if i is not None and f.name.startswith("aruco_"):
            out[int(i)] = f
    return out


def marker_frame(C, i):
    """Frame of C with aruco_id i"""
    out = None
    for f in C.getFrames():
        a = f.getAttributes().get("aruco_id")
        if a is not None and int(a) == i:
            out = f
    return out


def marker_position(cam, corners, frame):
    """World position of a detected marker centre on the plane of its model frame; None if not in front."""
    return cam.to_plane(marker_center(corners), frame.getPosition(), frame.getRotationMatrix()[:, 2])


def marker_positions(cam, markers, C, ids=None):
    """{id: world position} of the detected markers (only ids, if given) that have a frame in C."""
    frames = marker_frames(C)
    out = {}
    for i, q in markers.items():
        if i in frames and (ids is None or i in ids):
            p = marker_position(cam, q, frames[i])
            if p is not None:
                out[i] = p
    return out


def pnp_position(cam, corners, size):
    """World position of a marker centre by solvePnP of its corners, None if it fails.

    size: side of the black square
    """
    half = size / 2
    obj = np.array([[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]])  # TL TR BR BL
    ok, _, tvec = cv2.solvePnP(obj, corners, cam.K, cam.dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    return cam.T[:3, :3] @ tvec.ravel() + cam.position if ok else None


def detect_world(bot, C, camera, ids, real, show=True, offset=None):
    """{id: world position} of the markers ids seen now by camera (C must be synced).

    offset: world correction (x, y, z) added to every position (fixed calibration error of the camera)
    """
    rgb, cam = get_image(bot, C, camera, real)
    markers = detect_markers(rgb)
    out = marker_positions(cam, markers, C, ids)

    if offset is not None:
        out = {i: p + np.asarray(offset, float) for i, p in out.items()}

    if show:
        show_markers(camera, rgb, markers, [marker_center(markers[i]) for i in out])
    return out


def collect(bot, C, ids, real, frames=10, timeout=5.0, offset=None):
    """{id: median world position} of the markers ids over frames images of the wrist camera.

    offset: world correction (x, y, z) of the wrist camera's positions (fixed calibration error)
    """
    samples = {}
    t0 = time.time()
    n = 0
    while n < frames and time.time() - t0 < timeout:
        bot.sync(C, 0.1)
        for i, p in detect_world(bot, C, WRIST_CAMERA, ids, real, offset=offset).items():
            samples.setdefault(i, []).append(p)
        n += 1
    return {i: np.median(s, axis=0) for i, s in samples.items()}


def fit_planar(model, measured):
    """Rigid 2D transform (R 2x2, t) with measured ~ R @ model + t, from >= 2 point pairs (x, y)."""
    model_xy = np.asarray(model)[:, :2]
    measured_xy = np.asarray(measured)[:, :2]

    model_c = model_xy.mean(0)
    measured_c = measured_xy.mean(0)

    H = (model_xy - model_c).T @ (measured_xy - measured_c)
    U, _, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[1] *= -1
        R = Vt.T @ U.T
    return R, measured_c - R @ model_c


def planar_transform(dx, dy, dyaw):
    """4x4 world correction: turn by dyaw about world z, then shift by (dx, dy)."""
    D = np.eye(4)
    D[:2, :2] = [[np.cos(dyaw), -np.sin(dyaw)], [np.sin(dyaw), np.cos(dyaw)]]
    D[:2, 3] = [dx, dy]
    return D


def set_transform(C, name, T):
    """Put the frame name of C at the world pose T (4x4)."""
    f = C.getFrame(name)
    f.setPosition(T[:3, 3])
    f.setQuaternion(_quat(T[:3, :3]))


def apply_transform(C, frames, D):
    """Move frames (names) of C by the world correction D (4x4)."""
    for name in frames:
        set_transform(C, name, D @ C.getFrame(name).getTransform())


def localize(C, ids, measured, frames):
    """Move frames of C so that the model markers ids match measured {id: world pos} (>= 2 of ids).

    Returns (dx, dy, dyaw [rad], rms residual [m]) or None with fewer than 2 markers.
    """
    ids = [i for i in ids if i in measured]
    if len(ids) < 2:
        return None
    mf = marker_frames(C)
    model = np.array([mf[i].getPosition() for i in ids])
    meas = np.array([measured[i] for i in ids])
    R2, t2 = fit_planar(model, meas)
    dyaw = np.arctan2(R2[1, 0], R2[0, 0])
    apply_transform(C, frames, planar_transform(t2[0], t2[1], dyaw))
    res = (R2 @ model[:, :2].T).T + t2 - meas[:, :2]
    return t2[0], t2[1], dyaw, float(np.sqrt((res ** 2).sum(1).mean()))


def localize_board(C, measured):
    """Move the board frame of C to its base markers 0..3 in measured (>= 2), see localize."""
    return localize(C, bp.BOARD_BASE_IDS, measured, [bp.BOARD_FRAME])


def holder_frames(C, color):
    """The holder frame and its disc frames (not children of the holder in the model)."""
    discs = [n for n in C.getFrameNames() if n.startswith(f"disc_{color}_")]
    return [bp.HOLDER_FRAMES[color]] + discs


def localize_holder(C, color, measured, discs=None):
    """Move the holder frame of color to the holder markers in measured (>= 2), see localize; the discs
    ({frame: offset}, see disc_offsets) are put in its slots.
    """
    r = localize(C, list(bp.HOLDER_ARUCO[color]), measured, [bp.HOLDER_FRAMES[color]])
    if r is not None and discs:
        snap_discs(C, color, discs)
    return r


def look_above(bot, C, ids, height=bp.LOOK_HEIGHT):
    """Wrist camera height above the middle of the markers ids, looking down; False if no path."""
    centre = np.mean([marker_frames(C)[i].getPosition() for i in ids], axis=0)
    q = c4.ik_vertical(C, centre + [0, 0, height + c4.FINGER_PAD_Z], info="look", axis=None)
    path = c4.motion(C, q, vertical=(0.7, 1.0), info="look", axis=None)
    if path is None:
        return False
    c4.execute(bot, C, path)
    c4.settle(bot, C, 1.0)
    return True


def disc_offsets(C, color):
    """{disc frame: pose relative to the holder}, from the nominal model (call right after loading)."""
    Th = np.linalg.inv(C.getFrame(bp.HOLDER_FRAMES[color]).getTransform())
    return {n: Th @ C.getFrame(n).getTransform() for n in holder_frames(C, color)[1:]}


def snap_discs(C, color, offsets, bot=None):
    """Put the discs of C in their slots of the (localized) holder.

    bot: simulation only, also move the simulated discs there
    """
    Th = C.getFrame(bp.HOLDER_FRAMES[color]).getTransform()
    for n, rel in offsets.items():
        T = Th @ rel
        set_transform(C, n, T)
        if bot is not None:
            bot.cheat_setFramePose(n, list(T[:3, 3]) + list(_quat(T[:3, :3])))


def _quat(R):
    """Quaternion (w, x, y, z) of a rotation matrix."""
    w = np.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = np.copysign(np.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = np.copysign(np.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = np.copysign(np.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return [w, x, y, z]
