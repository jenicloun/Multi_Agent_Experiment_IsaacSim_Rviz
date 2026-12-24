"""Match robot collision links to the height of each solid in the packing tables."""
import math

import numpy as np
from scipy.spatial import ConvexHull

from assets import CFG, furniture, table_span
from local_geometry import TRAVEL_PADDING


def height_section(vertices, bottom, top):
    """Project the convex solid clipped to the closed, padded height interval."""
    z = vertices[:, 2]
    inside = (z >= bottom) & (z <= top)
    if z.max() < bottom or z.min() > top or inside.all():
        return vertices[inside, :2]
    points = [vertices[inside, :2]]
    # Vertices of a plane cut are intersections with the original solid's
    # edges. Using all crossing vertex pairs also handles unordered USD points.
    # The extra chords stay inside the same convex solid.
    for plane in (bottom, top):
        below, above = vertices[z < plane], vertices[z > plane]
        if not len(below) or not len(above):
            continue
        fraction = (plane - below[:, None, 2]) / (above[:, 2] - below[:, None, 2])
        xy = below[:, None, :2] + fraction[:, :, None] * (above[:, :2] - below[:, None, :2])
        points.append(xy.reshape(-1, 2))
    return np.vstack(points)


class Tables:
    def __init__(self):
        yaw = math.radians(CFG["table_yaw_deg"])
        rotation = np.array([[math.cos(yaw), math.sin(yaw)], [-math.sin(yaw), math.cos(yaw)]])
        self.rectangles = {}
        self.levels = []
        for name, center in CFG["tables"].items():
            solids = []
            for vertices, _ in furniture(name):
                low, high = vertices[:, 2].min(), vertices[:, 2].max()
                level = (float(low), float(high))
                if level not in self.levels:
                    self.levels.append(level)
                xy = vertices[:, :2] @ rotation + center
                solids.append((self.levels.index(level), xy.min(axis=0), xy.max(axis=0)))
            self.rectangles[tuple([*center, *table_span(name)])] = solids

    def sections(self, shapes):
        # Each measured link or payload solid is in base XY and floor-referenced Z.
        bands = []
        for bottom, top in self.levels:
            parts = [height_section(shape, bottom - TRAVEL_PADDING, top + TRAVEL_PADDING)
                     for shape in shapes]
            parts = [part for part in parts if len(part)]
            if not parts:
                bands.append([])
                continue
            cloud = np.vstack(parts)
            if len(cloud) > 2 and np.linalg.matrix_rank(cloud - cloud[0]) == 2:
                cloud = cloud[ConvexHull(cloud).vertices]
            bands.append(cloud.tolist())
        return bands

    def overlaps(self, wall, bands, positions, rotations, margin, extra, translation=False):
        # World-axis projections enclose each oriented link section. For a
        # translation their endpoint extrema also enclose all intermediate poses.
        padding = margin * np.abs(rotations).sum(axis=1) + extra
        for level, low, high in self.rectangles[tuple(wall)]:
            if not len(bands[level]):
                continue
            points = np.asarray(bands[level]) @ rotations + positions[:, None, :]
            lower, upper = points.min(axis=1) - padding, points.max(axis=1) + padding
            if translation:
                lower, upper = lower.min(axis=0, keepdims=True), upper.max(axis=0, keepdims=True)
            if np.any(np.all(upper >= low - 1e-9, axis=1) & np.all(lower <= high + 1e-9, axis=1)):
                return True
        return False
