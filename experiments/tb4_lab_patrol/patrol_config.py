"""Map coordinates and validation shared by the editor and the robot."""

from dataclasses import dataclass
from hashlib import sha256
import math
import os
from pathlib import Path

import cv2
import numpy as np
import yaml


DOOR_IDS = ("D1", "D2")


def numbers(values, count, field):
    if not isinstance(values, (list, tuple)) or len(values) != count:
        raise ValueError(f"{field} 必须包含 {count} 个数字")
    if any(isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value)
           for value in values):
        raise ValueError(f"{field} 必须是有限数字")
    return tuple(float(value) for value in values)


@dataclass(frozen=True)
class GridMap:
    path: Path
    image_path: Path
    image: np.ndarray
    free: np.ndarray
    resolution: float
    origin: tuple
    fingerprint: str

    @classmethod
    def load(cls, path):
        path = Path(path).resolve(strict=True)
        metadata = path.read_bytes()
        spec = yaml.safe_load(metadata)
        if not isinstance(spec, dict) or spec.get("mode", "trinary") != "trinary":
            raise ValueError("需要 ROS 2 trinary 导航地图")
        image_path = (path.parent / spec["image"]).resolve(strict=True)
        image_bytes = image_path.read_bytes()
        image = cv2.imdecode(np.frombuffer(image_bytes, np.uint8), cv2.IMREAD_GRAYSCALE)
        if image is None:
            raise ValueError(f"地图图片无法读取：{image_path}")
        origin = numbers(spec["origin"], 3, "地图原点")
        (resolution, free_threshold, occupied_threshold) = numbers(
            [spec["resolution"], spec["free_thresh"], spec["occupied_thresh"]], 3, "地图阈值"
        )
        if not (resolution > 0 and 0 <= free_threshold < occupied_threshold <= 1):
            raise ValueError("地图分辨率或阈值无效")
        probability = image / 255.0 if spec.get("negate") else 1.0 - image / 255.0
        digest = sha256(metadata + b"\0" + image_bytes).hexdigest()
        return cls(path, image_path, image, probability < free_threshold, resolution, origin, digest)

    def pixel_to_world(self, u, v):
        x, y, angle = self.origin
        dx = u * self.resolution
        dy = (self.image.shape[0] - v) * self.resolution
        return x + math.cos(angle) * dx - math.sin(angle) * dy, y + math.sin(angle) * dx + math.cos(angle) * dy

    def world_to_pixel(self, x, y):
        ox, oy, angle = self.origin
        dx, dy = x - ox, y - oy
        u = (math.cos(angle) * dx + math.sin(angle) * dy) / self.resolution
        v = self.image.shape[0] - (-math.sin(angle) * dx + math.cos(angle) * dy) / self.resolution
        return u, v

    def contains(self, point):
        u, v = self.world_to_pixel(*point[:2])
        return 0 <= v < self.image.shape[0] and 0 <= u < self.image.shape[1]

    def validate_pose(self, values, field):
        x, y, yaw = numbers(values, 3, field)
        u, v = self.world_to_pixel(x, y)
        if not self.contains((x, y)) or not self.free[int(v), int(u)]:
            raise ValueError(f"{field} 不在已建图的可行驶区域内")
        return x, y, math.atan2(math.sin(yaw), math.cos(yaw))


@dataclass(frozen=True)
class Door:
    name: str
    jambs: tuple
    alternate: tuple | None


@dataclass(frozen=True)
class Waypoint:
    name: str
    pose: tuple
    door: str | None = None


@dataclass(frozen=True)
class Mission:
    grid: GridMap
    start: tuple
    stops: tuple
    doors: dict

    @classmethod
    def load(cls, path):
        path = Path(path)
        spec = yaml.safe_load(path.read_text(encoding="utf-8"))
        if not isinstance(spec, dict) or spec.get("schema") != 1:
            raise ValueError("请使用标定工具生成巡检任务")
        return cls.validate(GridMap.load(path.parent / spec["map"]), spec)

    @classmethod
    def validate(cls, grid, spec):
        if spec.get("map_sha256") != grid.fingerprint:
            raise ValueError("地图已变化，请在当前地图上复核标点")
        start = grid.validate_pose(spec.get("start"), "固定起点")
        finish = grid.validate_pose(spec.get("finish", start), "终点")
        raw_doors = spec.get("doors")
        if not isinstance(raw_doors, dict) or set(raw_doors) != set(DOOR_IDS):
            raise ValueError("需要标定 D1 和 D2 两扇门")
        doors = {}
        for name in DOOR_IDS:
            door = raw_doors[name]
            a, b = (numbers(door[k], 2, f"{name} 门线") for k in ("a", "b"))
            if not all(grid.contains(p) for p in (a, b)) or not 0.4 <= math.dist(a, b) <= 3.0:
                raise ValueError(f"{name} 门线应跨过门框，宽度应为 0.4–3.0 米")
            alt = door.get("alternate")
            doors[name] = Door(name, (a, b), grid.validate_pose(alt, f"{name} 备用点") if alt is not None else None)

        route = spec.get("route")
        if not isinstance(route, list) or not route:
            raise ValueError("巡检路线为空")
        stops, names, observed = [], set(), set()
        for waypoint in route:
            name, door = waypoint["id"], waypoint.get("door")
            if not isinstance(name, str) or not name.strip() or name in names or name == "FINISH":
                raise ValueError("路点编号为空、重复或为保留编号 FINISH")
            names.add(name)
            pose = grid.validate_pose(waypoint.get("pose"), name)
            if door is not None:
                if door not in doors or door in observed:
                    raise ValueError(f"{name} 的门编号未知或重复")
                observed.add(door)
            stops.append(Waypoint(name, pose, door))
        if observed != set(DOOR_IDS) or not any(stop.door is None for stop in stops):
            raise ValueError("路线需要包含 D1、D2 的主观察点及至少一个实验室内巡航点")
        return cls(grid, start, (*stops, Waypoint("FINISH", finish)), doors)


def save_plan(path, grid, spec):
    path = Path(path).resolve()
    spec = dict(spec, schema=1, map=os.path.relpath(grid.path, path.parent), map_sha256=grid.fingerprint)
    Mission.validate(grid, spec)
    temporary = path.with_name(path.name + ".tmp")
    temporary.write_text(yaml.safe_dump(spec, sort_keys=False, allow_unicode=True), encoding="utf-8")
    temporary.replace(path)
