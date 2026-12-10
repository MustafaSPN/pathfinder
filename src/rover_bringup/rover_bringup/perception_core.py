import math

import cv2
import numpy as np

MEAN = np.array([0.485, 0.456, 0.406], np.float32)
STD = np.array([0.229, 0.224, 0.225], np.float32)


class OnnxNet:
    def __init__(self, path, threads=2):
        self.session = None
        try:
            import onnxruntime as ort
            ort.set_default_logger_severity(3)
            options = ort.SessionOptions()
            options.intra_op_num_threads = threads
            options.inter_op_num_threads = 1
            options.add_session_config_entry('session.intra_op.allow_spinning', '0')
            self.session = ort.InferenceSession(path, options, providers=['CPUExecutionProvider'])
            self.input_name = self.session.get_inputs()[0].name
            self.engine = 'onnxruntime ' + ort.__version__
        except Exception:
            self.net = cv2.dnn.readNetFromONNX(path)
            self.engine = 'cv2.dnn ' + cv2.__version__

    def __call__(self, x):
        if self.session is not None:
            return self.session.run(None, {self.input_name: x})[0]
        self.net.setInput(x)
        return self.net.forward()


def camera_rotation(pitch):
    c, s = math.cos(pitch), math.sin(pitch)
    tilt = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    optical_to_body = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)
    return tilt @ optical_to_body


def quat_to_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class GroundProjector:
    def __init__(self, intrinsics, rotation, translation, width, height, ground_z=-0.131):
        self.intrinsics = intrinsics
        self.rotation = np.asarray(rotation, float)
        self.translation = np.asarray(translation, float)
        self.width, self.height, self.ground_z = width, height, ground_z

    def rays(self, u, v):
        fx, fy, cx, cy = self.intrinsics
        d = np.stack([(u - cx) / fx, (v - cy) / fy, np.ones_like(u, dtype=float)], -1)
        return d @ self.rotation.T

    def project(self, u, v):
        d = self.rays(np.asarray(u, float), np.asarray(v, float))
        with np.errstate(divide='ignore', invalid='ignore'):
            s = (self.ground_z - self.translation[2]) / d[..., 2]
        s = np.where((d[..., 2] < -1e-3) & (s > 0), s, np.nan)
        return self.translation[0] + s * d[..., 0], self.translation[1] + s * d[..., 1]


class RoadModel:
    def __init__(self, path, threads=2):
        self.net = OnnxNet(path, threads)
        self(np.zeros((192, 256, 3), np.uint8))

    def __call__(self, bgr):
        x = cv2.resize(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), (256, 192)).astype(np.float32) / 255
        x = ((x - MEAN) / STD).transpose(2, 0, 1)[None].astype(np.float32)
        return np.asarray(self.net(x)).reshape(48, 64)


class RoadScanner:
    def __init__(self, projector, angle_min=-0.68, angle_max=0.68, angle_step=math.radians(1.0),
                 range_min=0.5, range_max=4.0, obstacle_threshold=0.35, min_cells=2):
        self.angle_min, self.angle_max, self.angle_step = angle_min, angle_max, angle_step
        self.count = int(round((angle_max - angle_min) / angle_step)) + 1
        self.range_min, self.range_max = range_min, range_max
        self.obstacle_threshold, self.min_cells = obstacle_threshold, min_cells
        sx, sy = projector.width / 64.0, projector.height / 48.0
        vv, uu = np.mgrid[0:48, 0:64].astype(float)
        gx, gy = projector.project((uu + 0.5) * sx, (vv + 0.5) * sy)
        r = np.hypot(gx, gy)
        a = np.arctan2(gy, gx)
        valid = np.isfinite(r) & (r >= range_min) & (r <= range_max) & (a >= angle_min) & (a <= angle_max)
        self.valid = valid
        self.cell_range = np.where(valid, r, np.inf)
        self.cell_bin = np.where(valid, np.round((a - angle_min) / angle_step), -1).astype(int)
        self.visible_range = np.full(self.count, np.nan)
        for b, rr in zip(self.cell_bin[valid], self.cell_range[valid]):
            cur = self.visible_range[b]
            self.visible_range[b] = rr if np.isnan(cur) else max(cur, rr)

    def __call__(self, prob):
        blocked = self.valid & (prob < self.obstacle_threshold)
        neighbours = cv2.filter2D(blocked.astype(np.float32), -1, np.ones((3, 3), np.float32),
                                  borderType=cv2.BORDER_CONSTANT)
        blocked &= neighbours >= 2
        ranges = np.where(np.isnan(self.visible_range), np.nan, np.inf)
        bins, dist = self.cell_bin[blocked], self.cell_range[blocked]
        if bins.size:
            order = np.lexsort((dist, bins))
            bins, dist = bins[order], dist[order]
            starts = np.r_[0, np.flatnonzero(np.diff(bins)) + 1]
            counts = np.diff(np.r_[starts, bins.size])
            for i0, c in zip(starts, counts):
                if c >= self.min_cells:
                    ranges[bins[i0]] = dist[i0 + self.min_cells - 1]
        return ranges, blocked


class PersonDetector:
    def __init__(self, path, threads=2, threshold=0.4):
        self.net = OnnxNet(path, threads)
        self.threshold = threshold
        self.size = 640
        if self.net.session is not None:
            shape = self.net.session.get_inputs()[0].shape
            if isinstance(shape[2], int):
                self.size = shape[2]
        self(np.zeros((self.size, self.size, 3), np.uint8))

    def __call__(self, bgr):
        size = self.size
        h, w = bgr.shape[:2]
        scale = size / max(h, w)
        nh, nw = int(h * scale), int(w * scale)
        canvas = np.full((size, size, 3), 114, np.uint8)
        top = (size - nh) // 2
        canvas[top:top + nh, :nw] = cv2.resize(bgr, (nw, nh))
        x = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB).transpose(2, 0, 1)[None].astype(np.float32) / 255
        out = np.asarray(self.net(x))[0].T
        scores = out[:, 4]
        mask = (scores > self.threshold) & (out[:, 4:].argmax(1) == 0)
        if not mask.any():
            return []
        boxes, scores = out[mask, :4], scores[mask]
        xyxy = np.c_[boxes[:, 0] - boxes[:, 2] / 2, boxes[:, 1] - boxes[:, 3] / 2 - top,
                     boxes[:, 0] + boxes[:, 2] / 2, boxes[:, 1] + boxes[:, 3] / 2 - top] / scale
        keep = cv2.dnn.NMSBoxes([[float(a), float(b), float(c - a), float(d - b)] for a, b, c, d in xyxy],
                                scores.tolist(), self.threshold, 0.5)
        return [(float(scores[i]), *np.clip(xyxy[i], 0, [w, h, w, h]).tolist()) for i in np.array(keep).ravel()]


def person_position(box, projector, max_range=12.0):
    _, x0, _, x1, y1 = box
    gx, gy = projector.project(np.array([(x0 + x1) / 2]), np.array([y1]))
    x, y = float(gx[0]), float(gy[0])
    if not np.isfinite(x) or math.hypot(x, y) > max_range:
        return None
    return x, y, y1 >= projector.height - 3


def refine_with_scan(position, ranges, angle_min, angle_step, window=math.radians(4)):
    if ranges is None:
        return position
    x, y = position[:2]
    a, r = math.atan2(y, x), math.hypot(x, y)
    i0 = max(0, int((a - window - angle_min) / angle_step))
    i1 = min(len(ranges), int((a + window - angle_min) / angle_step) + 1)
    if i1 <= i0:
        return position
    w = np.asarray(ranges[i0:i1], float)
    w = w[np.isfinite(w)]
    if w.size == 0:
        return position
    rd = float(np.min(w))
    if abs(rd - r) < max(0.8, 0.35 * r):
        return (rd * math.cos(a), rd * math.sin(a)) + tuple(position[2:])
    return position
