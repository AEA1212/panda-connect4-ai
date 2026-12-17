"""ArUco detection -> world positions, and board localization from the base markers.

Marker centre = camera ray through the crossing of the marker diagonals, intersected with the
marker plane of the scene model (its aruco_<id> frame): no marker size or depth needed.
The camera frames use the OpenCV axes (x right, y down, z forward).
Images come from bot.getImage only: getImageDepthPcl opens its own RealSense thread (device busy).
"""
import time

import cv2
import numpy as np

from utils import board_params as bp

DETECTOR = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, bp.ARUCO_DICT)),
                                   cv2.aruco.DetectorParameters())


def marker_frames(C):
    """{aruco id: frame} of the scene model."""
    out = {}
    for f in C.getFrames():
        i = f.getAttributes().get("aruco_id")
        if i is not None and f.name.startswith("aruco_"):
            out[int(i)] = f
    return out


def intrinsics(C, camera, shape, real):
    """K and distortion of camera, scaled from the calibrated resolution to the image size."""
    a = C.getFrame(camera).getAttributes()
    w, h = a.get("width", 848), a.get("height", 480)
    if "fxycxy" in a:  # the simulation renders with these too (without distortion)
        fx, fy, cx, cy = a["fxycxy"]
        dist = np.array(a.get("distortion", [0] * 5), float) if real else np.zeros(5)
    else:  # focalLength (in image heights), principal point at the centre
        fx = fy = a["focalLength"] * h
        cx, cy = w / 2, h / 2
        dist = np.zeros(5)
    s = shape[1] / w
    return np.array([[fx * s, 0, cx * s], [0, fy * s, cy * s], [0, 0, 1]]), dist


def diagonal_crossing(q):
    """Image of the marker centre: crossing of the diagonals TL-BR and TR-BL (exact under perspective)."""
    hom = lambda p: np.array([p[0], p[1], 1.0])
    x = np.cross(np.cross(hom(q[0]), hom(q[2])), np.cross(hom(q[1]), hom(q[3])))
    return x[:2] / x[2]


def detect_world(bot, C, camera, ids, real, show=True, offset=None):
    """{id: world position} of the markers ids seen now by camera (C must be synced).

    offset: world correction (x, y, z) added to every position (fixed calibration error of the camera)
    """
    rgb = np.asarray(bot.getImage(camera), dtype=np.uint8)
    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    corners, found, _ = DETECTOR.detectMarkers(bgr)
    out = {}
    if found is not None:
        frames = marker_frames(C)
        K, dist = intrinsics(C, camera, rgb.shape, real)
        T = C.getFrame(camera).getTransform()
        for c, i in zip(corners, found.flatten()):
            i = int(i)
            if i not in ids or i not in frames:
                continue
            px = diagonal_crossing(c.reshape(4, 2).astype(np.float64))
            cv2.drawMarker(bgr, tuple(int(v) for v in px), (0, 0, 255), cv2.MARKER_CROSS, 20, 2)
            n = cv2.undistortPoints(px.reshape(1, 1, 2), K, dist).ravel()
            d = T[:3, :3] @ np.array([n[0], n[1], 1.0])
            p0, normal = frames[i].getPosition(), frames[i].getRotationMatrix()[:, 2]
            if abs(d @ normal) < 1e-6:
                continue
            t = (p0 - T[:3, 3]) @ normal / (d @ normal)
            if t > 0:
                out[i] = T[:3, 3] + t * d + (0 if offset is None else np.asarray(offset, float))
    if show:
        cv2.aruco.drawDetectedMarkers(bgr, corners, found)
        cv2.imshow(camera, bgr)
        cv2.waitKey(1)
    return out


def collect(bot, C, cameras, ids, real, frames=10, timeout=5.0, wrist_offset=None):
    """{id: median world position} over frames images of all cameras.

    wrist_offset: world correction (x, y, z) of the wrist camera camera_0's positions
    """
    samples = {}
    t0 = time.time()
    n = 0
    while n < frames and time.time() - t0 < timeout:
        bot.sync(C, 0.1)
        for cam in cameras:
            for i, p in detect_world(bot, C, cam, ids, real,
                                             offset=wrist_offset if cam == "camera_0" else None).items():
                samples.setdefault(i, []).append(p)
        n += 1
    return {i: np.median(s, axis=0) for i, s in samples.items()}


def fit_planar(model, measured):
    """Rigid 2D transform (R 2x2, t) with measured ~ R @ model + t, from >= 2 point pairs (x, y)."""
    A, B = np.asarray(model)[:, :2], np.asarray(measured)[:, :2]
    ca, cb = A.mean(0), B.mean(0)
    H = (A - ca).T @ (B - cb)
    U, _, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[1] *= -1
        R = Vt.T @ U.T
    return R, cb - R @ ca


def planar_transform(dx, dy, dyaw):
    """4x4 world correction: turn by dyaw about world z, then shift by (dx, dy)."""
    D = np.eye(4)
    D[:2, :2] = [[np.cos(dyaw), -np.sin(dyaw)], [np.sin(dyaw), np.cos(dyaw)]]
    D[:2, 3] = [dx, dy]
    return D


def apply_transform(C, frames, D):
    """Move frames (names) of C by the world correction D (4x4)."""
    for name in frames:
        f = C.getFrame(name)
        T = D @ f.getTransform()
        f.setPosition(T[:3, 3])
        f.setQuaternion(_quat(T[:3, :3]))


def localize(C, ids, measured, frames):
    """Move frames of C so that the model markers ids match measured {id: world pos} (>= 2 of ids).

    Only x, y and the turn about z: things standing on the table (the height comes from the model).
    frames: the frame carrying the markers first, then any frames to move along (e.g. loose discs).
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


def localize_holder(C, color, measured):
    """Move the holder frame of color to the holder markers in measured (>= 2), see localize.

    Its discs are not children of the holder: put them in their slots with snap_discs.
    """
    return localize(C, list(bp.HOLDER_ARUCO[color]), measured, [bp.HOLDER_FRAMES[color]])


def disc_offsets(C, color):
    """{disc frame: pose relative to the holder}, from the nominal model (call right after loading)."""
    Th = np.linalg.inv(C.getFrame(bp.HOLDER_FRAMES[color]).getTransform())
    return {n: Th @ C.getFrame(n).getTransform() for n in holder_frames(C, color)[1:]}


def snap_discs(C, color, offsets, bot=None):
    """Put the discs of C in their slots of the (localized) holder.

    bot: simulation only, also move the simulated discs there (bot.sync writes their poses into C;
    the holder fit is off by < 1 mm, enough for the model holder to overlap discs left where they were)
    """
    Th = C.getFrame(bp.HOLDER_FRAMES[color]).getTransform()
    for n, rel in offsets.items():
        T = Th @ rel
        f = C.getFrame(n)
        f.setPosition(T[:3, 3])
        f.setQuaternion(_quat(T[:3, :3]))
        if bot is not None:
            bot.cheat_setFramePose(n, list(T[:3, 3]) + list(_quat(T[:3, :3])))


def _quat(R):
    """Quaternion (w, x, y, z) of a rotation matrix."""
    w = np.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = np.copysign(np.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = np.copysign(np.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = np.copysign(np.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return [w, x, y, z]
