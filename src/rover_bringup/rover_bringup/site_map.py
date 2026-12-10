import json
import math
import os

import cv2
import numpy as np
import yaml

EARTH_RADIUS = 6378137.0


class SiteMap:
    def __init__(self, directory):
        self.directory = os.path.realpath(os.path.expanduser(directory))
        self.name = os.path.basename(self.directory)
        with open(os.path.join(self.directory, 'map.yaml')) as f:
            meta = yaml.safe_load(f)
        with open(os.path.join(self.directory, 'origin.json')) as f:
            origin = json.load(f)
        self.lat0 = float(origin.get('lat', origin.get('enlem0')))
        self.lon0 = float(origin.get('lon', origin.get('boylam0')))
        self.resolution = float(meta['resolution'])
        self.origin_east = float(meta['origin'][0])
        self.origin_north = float(meta['origin'][1])
        image = cv2.imread(os.path.join(self.directory, meta['image']), cv2.IMREAD_GRAYSCALE)
        if image is None:
            raise FileNotFoundError(meta['image'])
        prob = image.astype(np.float32) / 255.0
        if not int(meta.get('negate', 0)):
            prob = 1.0 - prob
        occupied = prob > float(meta.get('occupied_thresh', 0.65))
        free = prob < float(meta.get('free_thresh', 0.196))
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        free_u8 = free.astype(np.uint8)
        free_u8 = cv2.morphologyEx(free_u8, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3)))
        free_u8 = cv2.morphologyEx(free_u8, cv2.MORPH_CLOSE, kernel)
        self.free = free_u8.astype(bool) & ~occupied
        self.occupied = occupied
        self.height, self.width = image.shape

    def to_enu(self, lat, lon):
        east = math.radians(lon - self.lon0) * EARTH_RADIUS * math.cos(math.radians(self.lat0))
        north = math.radians(lat - self.lat0) * EARTH_RADIUS
        return east, north

    def to_latlon(self, east, north):
        lat = self.lat0 + math.degrees(north / EARTH_RADIUS)
        lon = self.lon0 + math.degrees(east / (EARTH_RADIUS * math.cos(math.radians(self.lat0))))
        return lat, lon

    def to_pixel(self, east, north):
        col = int(math.floor((east - self.origin_east) / self.resolution))
        row = self.height - 1 - int(math.floor((north - self.origin_north) / self.resolution))
        return row, col

    def pixel_center(self, row, col):
        east = self.origin_east + (col + 0.5) * self.resolution
        north = self.origin_north + (self.height - row - 0.5) * self.resolution
        return east, north

    def extent(self):
        return {'west': self.origin_east, 'south': self.origin_north,
                'east': self.origin_east + self.width * self.resolution,
                'north': self.origin_north + self.height * self.resolution}

    def info(self):
        return {'available': True, 'name': self.name, 'lat0': self.lat0, 'lon0': self.lon0,
                'resolution': self.resolution, 'width': self.width, 'height': self.height,
                'extent': self.extent(), 'drivable_m2': round(float(self.free.sum()) * self.resolution ** 2, 1)}

    def render_png(self):
        rgba = np.zeros((self.height, self.width, 4), np.uint8)
        rgba[self.free] = (226, 232, 240, 235)
        rgba[self.occupied] = (71, 85, 105, 240)
        edge = cv2.morphologyEx(self.free.astype(np.uint8), cv2.MORPH_GRADIENT,
                                cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))).astype(bool) & self.free
        rgba[edge] = (148, 163, 184, 255)
        ok, png = cv2.imencode('.png', cv2.cvtColor(rgba, cv2.COLOR_RGBA2BGRA))
        return png.tobytes() if ok else b''

    def classify(self, lat, lon, max_shift_m=4.0):
        east, north = self.to_enu(lat, lon)
        row, col = self.to_pixel(east, north)
        inside = 0 <= row < self.height and 0 <= col < self.width
        if inside and self.free[row, col]:
            return {'status': 'road', 'lat': lat, 'lon': lon, 'shift_m': 0.0}
        radius = int(math.ceil(max_shift_m / self.resolution))
        r0, r1 = max(row - radius, 0), min(row + radius + 1, self.height)
        c0, c1 = max(col - radius, 0), min(col + radius + 1, self.width)
        if r0 < r1 and c0 < c1:
            rows, cols = np.nonzero(self.free[r0:r1, c0:c1])
            if rows.size:
                d2 = (rows + r0 - row) ** 2 + (cols + c0 - col) ** 2
                k = int(np.argmin(d2))
                shift = math.sqrt(float(d2[k])) * self.resolution
                if shift <= max_shift_m:
                    e, n = self.pixel_center(int(rows[k] + r0), int(cols[k] + c0))
                    slat, slon = self.to_latlon(e, n)
                    return {'status': 'snapped', 'lat': slat, 'lon': slon, 'shift_m': round(shift, 2)}
        return {'status': 'off' if inside else 'outside', 'lat': lat, 'lon': lon, 'shift_m': None}

    def cost_grid(self, resolution, off_road_cost, obstacle_cost):
        factor = max(1, int(round(resolution / self.resolution)))
        rows = int(math.ceil(self.height / factor))
        cols = int(math.ceil(self.width / factor))
        pad = ((0, rows * factor - self.height), (0, cols * factor - self.width))
        free = np.pad(self.free, pad).reshape(rows, factor, cols, factor).mean(axis=(1, 3))
        occ = np.pad(self.occupied, pad).reshape(rows, factor, cols, factor).mean(axis=(1, 3))
        grid = np.full((rows, cols), off_road_cost, np.int8)
        grid[(free >= 0.3) & (occ < 0.15)] = 0
        grid[occ >= 0.15] = obstacle_cost
        grid = np.flipud(grid)
        top = self.origin_north + self.height * self.resolution
        south = top - rows * factor * self.resolution
        return grid, self.origin_east, south, factor * self.resolution


def load_site_map(directory):
    path = os.path.expanduser(directory or '')
    if not path or not os.path.isfile(os.path.join(path, 'map.yaml')):
        return None
    return SiteMap(path)
