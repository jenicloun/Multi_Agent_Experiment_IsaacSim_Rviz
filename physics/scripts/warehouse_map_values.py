"""선택한 PNG·ROS YAML에서 점유 상태와 그림 좌표를 읽는다."""
from dataclasses import dataclass
from pathlib import Path
from functools import cached_property
import math

import numpy as np
from PIL import Image
import yaml


@dataclass(frozen=True)
class SquareGrid:
    """ROS origin is the outer corner of cell (0,0). Cell indices grow along grid X,Y."""
    origin: tuple
    resolution: float
    width: int
    height: int

    @cached_property
    def axes(self):
        yaw=self.origin[2]
        c,s=math.cos(yaw),math.sin(yaw)
        return np.array([[c,s],[-s,c]])

    def local(self,xy):
        return (np.asarray(xy)-self.origin[:2]) @ self.axes.T

    def world(self,xy):
        return np.asarray(xy) @ self.axes + self.origin[:2]

    def corners(self,ij):
        return self.world(np.asarray(ij)*self.resolution)

    def centers(self,ij):
        return self.corners(np.asarray(ij)+.5)

    def indices(self,xy):
        scaled=self.local(xy)/self.resolution
        # Stabilize exact shared boundaries after floating-point rigid transforms.
        nearest=np.rint(scaled)
        eps=8*np.finfo(float).eps*np.maximum(1.,np.abs(scaled)+max(abs(v) for v in self.origin[:2])/self.resolution)
        return np.floor(np.where(abs(scaled-nearest)<=eps,nearest,scaled)).astype(int)

    def image_row(self,j):
        return self.height-1-j

    def rectangle_mask(self,rectangles):
        """Conservative separating-axis test for closed metric rectangles versus cell squares."""
        j,i=np.indices((self.height,self.width))
        points=self.centers(np.stack((i,j),axis=-1))
        mask=np.zeros(i.shape,dtype=bool)
        half=self.resolution/2
        for x,y,w,d in rectangles:
            delta=points-[x,y]
            ext=np.array([w,d])/2
            world_hit=np.all(abs(delta)<=ext+half*abs(self.axes).sum(axis=0)+1e-12,axis=-1)
            local_hit=np.all(abs(delta@self.axes.T)<=half+abs(self.axes)@ext+1e-12,axis=-1)
            mask|=world_hit & local_hit
        return mask

    def lines(self):
        for i in range(self.width+1):
            yield self.corners([[i,0],[i,self.height]])
        for j in range(self.height+1):
            yield self.corners([[0,j],[self.width,j]])

    def clipped_lines(self, polygon):
        """Intersect the map lattice with the closed, possibly concave floor polygon."""
        vertices = self.local(polygon) / self.resolution
        nearest = np.rint(vertices)
        vertices = np.where(abs(vertices-nearest) < 1.e-8, nearest, vertices)
        for axis, count, length in ((0, self.width, self.height), (1, self.height, self.width)):
            u, v = vertices[:, axis], vertices[:, 1-axis]
            end_u, end_v = np.roll(u, -1), np.roll(v, -1)
            for k in range(max(0, math.ceil(min(u))), min(count, math.floor(max(u)))+1):
                crosses = (u > k) != (end_u > k)
                hits = sorted(v[crosses] + (k-u[crosses]) *
                              (end_v[crosses]-v[crosses]) / (end_u[crosses]-u[crosses]))
                spans = list(zip(hits[::2], hits[1::2], strict=True))
                along = (u == k) & (end_u == k)
                spans.extend((min(a,b),max(a,b)) for a,b in zip(v[along], end_v[along]))
                merged = []
                for lo, hi in sorted(spans):
                    lo, hi = max(0., lo), min(length, hi)
                    if hi <= lo:
                        continue
                    if merged and lo <= merged[-1][1]:
                        merged[-1][1] = max(merged[-1][1], hi)
                    else:
                        merged.append([lo, hi])
                for lo, hi in merged:
                    ends = [[k, lo], [k, hi]] if axis == 0 else [[lo, k], [hi, k]]
                    yield self.corners(ends)

    def metadata(self):
        return dict(frame="map",origin_xy_yaw=self.origin,resolution_m=self.resolution,
                    width=self.width,height=self.height,origin_convention="lower_left_outer_corner",
                    cell_center="origin.xy + R(origin.yaw) @ ((i+0.5,j+0.5) * resolution)",
                    image_row="height - 1 - j",heading_zero="positive_grid_x")


@dataclass
class WarehouseMap:
    config: dict
    pixels: np.ndarray
    occupied: np.ndarray
    image_path: Path

    @cached_property
    def grid(self):
        height,width=self.occupied.shape
        return SquareGrid(tuple(self.config["origin"]),float(self.config["resolution"]),width,height)

    def pixel(self,x,y):
        i,j=self.grid.indices((x,y))
        return int(i),int(self.grid.image_row(j))


def read_warehouse_map(filename):
    config = yaml.safe_load(filename.read_text())
    if config.get("mode","trinary")!="trinary":
        raise ValueError("이 검증은 장애물·빈 곳·미확인의 세 상태 지도를 대상으로 합니다.")
    path = filename.parent/config["image"]
    with Image.open(path) as image:
        rgba = np.asarray(image.convert("RGBA"))
    if np.any(rgba[:,:,0]!=rgba[:,:,1]) or np.any(rgba[:,:,1]!=rgba[:,:,2]) or np.any(rgba[:,:,3]!=255):
        raise ValueError("이 지도 검증에는 완전히 불투명한 회색조 그림이 필요합니다.")
    pixels = rgba[:,:,0]
    value = pixels.astype(float)/255.
    probability = value if config["negate"] else 1.-value
    grid = np.full(pixels.shape,-1,dtype=np.int8)
    grid[probability>config["occupied_thresh"]] = 100
    grid[probability<config["free_thresh"]] = 0
    return WarehouseMap(config,pixels,grid,path)
