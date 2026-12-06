"""Computer vision helpers for the front camera.

Pure OpenCV/NumPy code, no ROS imports: this module can be unit-tested
offline (see powerline_survey/test/vision_selftest.py).
"""

import math

import cv2
import numpy as np

PLATE_SIZE = 0.20          # blue plate side, metres
PLATE_OFFSET = 0.22        # plate plane -> tower centre, metres

# HSV ranges (OpenCV: H in 0..179, S and V in 0..255)
BLUE_LOW = (95, 90, 35)
BLUE_HIGH = (140, 255, 255)

COLOR_RANGES = {
    # красный с запасом по тени: тёмный красный держит S>100 при V~25-45,
    # а brown начинается с H=8 — конфликта нет. Без запаса тенистый
    # дефектный изолятор выпадал из всех масок, и его номер крала
    # тёмная арматура ("ok" вместо "defect")
    "red": [((0, 100, 25), (7, 255, 255)), ((170, 100, 25), (179, 255, 255))],
    "brown": [((8, 70, 25), (26, 255, 200))],
    # насыщенность срезана: тенистая brown-изоляция (S 60-80) не должна
    # проваливаться в «black» и красть голоса у wear
    "black": [((0, 0, 0), (179, 60, 55))],
}

STATE_BY_COLOR = {"black": "ok", "brown": "wear", "red": "defect"}


class CameraModel:
    """Pinhole model used to turn pixel coordinates into 3D bearings."""

    def __init__(self, width=640, height=480, hfov=2.0943951023931953, K=None):
        self.width = int(width)
        self.height = int(height)
        if K is not None and len(K) >= 6 and K[0] > 0:
            self.fx, self.fy = float(K[0]), float(K[4])
            self.cx, self.cy = float(K[2]), float(K[5])
        else:
            self.fx = self.width / (2.0 * math.tan(hfov / 2.0))
            self.fy = self.fx
            self.cx = (self.width - 1) / 2.0
            self.cy = (self.height - 1) / 2.0

    def from_camera_info(self, message):
        self.width = message.width
        self.height = message.height
        k = list(message.K)
        if k[0] > 0:
            self.fx, self.fy = k[0], k[4]
            self.cx, self.cy = k[2], k[5]
        return self


def detect_blue_plate(bgr, min_area=50, max_area=None):
    """Return the largest blue quadrilateral or None."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array(BLUE_LOW), np.array(BLUE_HIGH))
    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best = None
    for contour in contours:
        area = cv2.contourArea(contour)
        if area < min_area:
            continue
        if max_area is not None and area > max_area:
            continue
        x, y, w, h = cv2.boundingRect(contour)
        if h == 0:
            continue
        aspect = float(w) / float(h)
        if aspect < 0.55 or aspect > 1.8:
            continue
        if area < 0.45 * w * h:  # too sparse to be a plate
            continue
        if best is None or area > best["area"]:
            rect = cv2.minAreaRect(contour)
            best = {
                "u": float(x + w / 2.0),
                "v": float(y + h / 2.0),
                "w": float(w),
                "h": float(h),
                "area": float(area),
                "bbox": (int(x), int(y), int(w), int(h)),
                "quad": _order_quad(cv2.boxPoints(rect)),
            }
    return best


def _order_quad(points):
    """Order four points as top-left, top-right, bottom-right, bottom-left."""
    quad = np.asarray(points, dtype=np.float32).reshape(-1, 2)
    if quad.shape[0] != 4:
        return None
    sums = quad.sum(axis=1)
    diffs = np.diff(quad, axis=1).ravel()
    return np.array([quad[np.argmin(sums)], quad[np.argmin(diffs)],
                     quad[np.argmax(sums)], quad[np.argmax(diffs)]],
                    dtype=np.float32)


def _blobs(mask, min_area, max_area):
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    result = []
    for contour in contours:
        area = cv2.contourArea(contour)
        if area < min_area or area > max_area:
            continue
        x, y, w, h = cv2.boundingRect(contour)
        if h < 6 or w < 3:
            continue
        # Insulators are cylinders: clearly taller than wide.  This also
        # rejects the square black cells of the ArUco field on the floor.
        if float(h) / float(w) < 1.1:
            continue
        result.append({
            "u": float(x + w / 2.0),
            "v": float(y + h / 2.0),
            "w": float(w),
            "h": float(h),
            "area": float(area),
            "bbox": (int(x), int(y), int(w), int(h)),
        })
    return result


def detect_insulators(bgr, min_area=40, max_area=8000):
    """Return colour blobs: list of {'u','v','w','h','area','color'}."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    kernel = np.ones((3, 3), np.uint8)
    found = []
    used = np.zeros(hsv.shape[:2], dtype=bool)

    for color in ("red", "brown", "black"):
        mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
        for low, high in COLOR_RANGES[color]:
            mask |= cv2.inRange(hsv, np.array(low), np.array(high))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)

        for blob in _blobs(mask, min_area, max_area):
            x, y, w, h = blob["bbox"]
            if used[y:y + h, x:x + w].mean() > 0.35:
                continue  # already claimed by a more specific colour
            used[y:y + h, x:x + w] = True
            blob["color"] = color
            found.append(blob)

    found.sort(key=lambda item: item["area"], reverse=True)
    return found


def assign_numbers(plate, blobs):
    """Map four colour blobs to insulator numbers 1..4.

    Numbers are defined for the front view of the tower:
    1 = top right, 2 = top left, 3 = bottom left, 4 = bottom right.

    Instead of relying on a global top/bottom split (which happily picks up
    dark lattice bars), every number has an expected position relative to
    the blue plate, expressed in plate widths.  The observed insulators sit
    0.6 m to the sides and 0.3/0.6 m above the plate centre, i.e. 3 and 1.5
    plate widths for a 0.2 m plate.
    """
    if plate is None or not blobs:
        return []
    scale = max(plate.get("w", 0.0), plate.get("h", 0.0), 12.0)

    # Табличка при осмотре (камера выше таблички) видна сверху и
    # сжимается по вертикали: h/w ≈ cos(угла места). Смещения изоляторов
    # относительно центра таблички в пикселях сжимаются пропорционально —
    # ожидаемые позиции учитывают сжатие, иначе цветная изоляция уходит
    # из cost-гейта и её номер крадёт тёмная арматура
    pw = float(plate.get("w", 0.0) or scale)
    ph = float(plate.get("h", 0.0) or scale)
    compress = min(1.0, ph / pw) if pw > 1.0 else 1.0
    compress = max(compress, 0.55)
    off_up = 3.0 * scale * compress
    off_mid = 1.5 * scale * compress

    expected = {
        1: (plate["u"] + 3.0 * scale, plate["v"] - off_up),
        2: (plate["u"] - 3.0 * scale, plate["v"] - off_up),
        3: (plate["u"] - 3.0 * scale, plate["v"] - off_mid),
        4: (plate["u"] + 3.0 * scale, plate["v"] - off_mid),
    }

    # помехоустойчивость: вытянутые и oversized-пятна отбрасываем — тёмные
    # конструкции (решётка опоры, бары 10x70 px в кадре камеры) иначе крадут
    # номера у настоящих изоляторов
    max_side = 45.0
    max_area = 4.0 * scale * scale
    available = [b for b in blobs
                 if 25 <= b["area"] <= max_area
                 and b["bbox"][2] <= max_side and b["bbox"][3] <= max_side]
    chosen = {}
    for number in (1, 2, 3, 4):
        eu, ev = expected[number]
        candidates = []
        for blob in available:
            du = (blob["u"] - eu) / max(0.9 * scale, 1.0)
            dv = (blob["v"] - ev) / max(0.9 * scale, 1.0)
            cost = du * du + dv * dv
            if cost > 5.0:  # farther than ~2.2 plate widths
                continue
            candidates.append((cost, blob))
        if not candidates:
            return []
        best_cost, best = min(candidates, key=lambda c: c[0])
        # цветной приоритет: тёмная арматура рядом с цветным изолятором не
        # должна красть его номер, если цветное пятно стоит почти там же
        colored = [(cost, b) for cost, b in candidates
                   if b["color"] in ("red", "brown")
                   and cost <= best_cost + 2.0]
        if colored:
            best_cost, best = min(colored, key=lambda c: c[0])
        chosen[number] = best
        available.remove(best)

    return [{"number": number, "color": chosen[number]["color"]}
            for number in (1, 2, 3, 4)]



def plate_to_world(plate, camera, pose, plate_size=PLATE_SIZE, offset=PLATE_OFFSET,
                   camera_offset=(0.0, 0.0, 0.0)):
    """Estimate the tower base centre from one blue-plate detection.

    ``pose`` is (x, y, z, yaw) of the drone in the aruco_map frame and
    ``camera_offset`` is the camera position in the body frame.  The plate is
    solved with IPPE (its true size is known), which yields both the plate
    centre and the plate normal; the tower centre is 0.22 m behind the plate
    along that normal.  If the quad is missing the apparent-size method is
    used instead.

    Returns (x, y, z, distance, normal_yaw) or None.  ``normal_yaw`` is the
    azimuth of the outward plate normal, i.e. the direction from the tower
    towards an observer standing in front of the plate.
    """
    if plate is None or camera is None:
        return None
    centre_cam, normal_cam = _solve_plate(plate, camera, plate_size)
    ox, oy, oz = camera_offset
    x, y, z, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)

    if centre_cam is not None:
        # optical frame (+X right, +Y down, +Z forward)
        # -> body frame (+X forward, +Y left, +Z up)
        body_x = float(centre_cam[2]) + ox
        body_y = float(-centre_cam[0]) + oy
        body_z = float(-centre_cam[1]) + oz
        normal_body = np.array([normal_cam[2], -normal_cam[0], -normal_cam[1]],
                               dtype=float)
    else:
        dx = (plate["u"] - camera.cx) / camera.fx
        dy = (plate["v"] - camera.cy) / camera.fy
        # the plate is square: the larger box side is the least foreshortened
        apparent = max(plate.get("w", 0.0), plate.get("h", 0.0), 1.0)
        forward = camera.fx * plate_size / apparent
        body_x = forward + ox
        body_y = -dx * forward + oy
        body_z = -dy * forward + oz
        normal_body = np.array([1.0, 0.0, 0.0])

    plate_x = x + body_x * c - body_y * s
    plate_y = y + body_x * s + body_y * c
    plate_z = z + body_z

    nx = normal_body[0] * c - normal_body[1] * s
    ny = normal_body[0] * s + normal_body[1] * c
    length = math.hypot(nx, ny)
    if length < 1e-3:  # degenerate solve: fall back to the viewing direction
        nx, ny = x - plate_x, y - plate_y
        length = math.hypot(nx, ny)
        if length < 1e-3:
            return None
    nx, ny = nx / length, ny / length
    # the normal has to point from the plate towards the drone
    if (x - plate_x) * nx + (y - plate_y) * ny < 0.0:
        nx, ny = -nx, -ny

    centre_x = plate_x - nx * offset
    centre_y = plate_y - ny * offset
    distance = math.hypot(x - centre_x, y - centre_y)
    return (centre_x, centre_y, plate_z, distance, math.atan2(ny, nx))


def _solve_plate(plate, camera, plate_size):
    """Solve the plate pose with IPPE; returns (centre_cam, normal_cam)."""
    quad = plate.get("quad")
    if quad is None:
        return None, None
    half = plate_size / 2.0
    model = np.array([[-half, half, 0.0], [half, half, 0.0],
                      [half, -half, 0.0], [-half, -half, 0.0]], dtype=np.float64)
    k = np.array([[camera.fx, 0.0, camera.cx],
                  [0.0, camera.fy, camera.cy],
                  [0.0, 0.0, 1.0]], dtype=np.float64)
    flags = getattr(cv2, "SOLVEPNP_IPPE_SQUARE", cv2.SOLVEPNP_ITERATIVE)
    try:
        ok, rvec, tvec = cv2.solvePnP(model, np.asarray(quad, dtype=np.float64), k,
                                      None, flags=flags)
    except cv2.error:
        return None, None
    if not ok:
        return None, None
    rotation, _ = cv2.Rodrigues(rvec)
    centre = tvec.reshape(3)
    normal = rotation[:, 2].copy()
    if float(np.dot(normal, centre)) > 0.0:  # make it point at the camera
        normal = -normal
    if float(centre[2]) <= 0.0:  # plate behind the camera
        return None, None
    return centre, normal


def fuse_points(points):
    """Median fusion of several (x, y) estimates."""
    if not points:
        return None
    xs = sorted(p[0] for p in points)
    ys = sorted(p[1] for p in points)
    mid = len(points) // 2
    return (xs[mid], ys[mid])
