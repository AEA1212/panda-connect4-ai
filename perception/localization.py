import cv2

DICTIONARY = cv2.aruco.DICT_5X5_50


def detect_markers(rgb):
    """Detected ArUco markers: {id: corners (4 x 2)}."""
    raise NotImplementedError


def estimate_pose(C, cam, markers, frame, ids):
    """World pose (4x4) of frame from the detected markers with ids, None if too few are seen."""
    raise NotImplementedError


def localize_board(C, cam, markers):
    """Board pose from markers 0..5; updates the board frame of C."""
    raise NotImplementedError


def localize_holder(C, cam, markers, color):
    """Holder pose from markers 6..9 (red) / 10..13 (yellow); updates the holder frame of C."""
    raise NotImplementedError
