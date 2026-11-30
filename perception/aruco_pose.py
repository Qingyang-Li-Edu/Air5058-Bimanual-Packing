"""ArUco detection + PnP pose (IPPE_SQUARE). Returns marker poses in the world frame."""
import cv2
import numpy as np

_DET = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),
                               cv2.aruco.DetectorParameters())
PANEL = 0.13                       # printed panel incl. 1-cell quiet zone (item markers)
BLACK = PANEL * 6 / 8              # the black square that ArUco actually measures
FLAP_BLACK = 0.09 * 6 / 8          # flap markers: 9 cm panel


def detect(img_rgb):
    gray = cv2.cvtColor(img_rgb, cv2.COLOR_RGB2GRAY)
    corners, ids, _ = _DET.detectMarkers(gray)
    if ids is None:
        return {}
    return {int(i): c.reshape(4, 2) for i, c in zip(ids.ravel(), corners)}


def marker_tilts(corners, cam, black=BLACK):
    """Both IPPE solutions for a planar square: (tilt of the marker normal from vertical in deg, world position).
    A small marker far away has a two-fold orientation ambiguity, so callers pick the solution their prior supports."""
    h = black / 2
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)
    n, rvecs, tvecs, _ = cv2.solvePnPGeneric(obj, corners.astype(np.float32), cam.K, None,
                                             flags=cv2.SOLVEPNP_IPPE_SQUARE)
    out = []
    for rvec, tvec in zip(rvecs[:n], tvecs[:n]):
        R_cm, _ = cv2.Rodrigues(rvec)
        R, t = cam.to_world(R_cm, tvec.ravel())
        out.append((float(np.degrees(np.arccos(np.clip(abs(R[2, 2]), 0.0, 1.0)))), t))
    return out


def marker_pose(corners, cam, black=BLACK):
    """Pose of the marker frame (z = outward normal) in the world frame, or None."""
    h = black / 2
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)
    ok, rvec, tvec = cv2.solvePnP(obj, corners.astype(np.float32), cam.K, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    R_cm, _ = cv2.Rodrigues(rvec)
    R, t = cam.to_world(R_cm, tvec.ravel())
    return R, t
