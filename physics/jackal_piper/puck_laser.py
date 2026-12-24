"""고정된 한 회전의 16채널 광선을 Isaac 물리 장면에 발사한다."""
import numpy as np


class Puck:
    def __init__(self, parent, model, spec, robot_root="/Robot"):
        from isaacsim.sensors.experimental.physics import Raycast, RaycastSensor
        self.spec = spec
        self.own_prefix = robot_root.rstrip("/")+"/"
        self.period = 60 // spec["frequency_hz"]
        if self.period * spec["frequency_hz"] != 60:
            raise ValueError("Puck 주기는 물리 60 Hz의 정수 분주여야 합니다.")
        az, el = np.meshgrid(np.arange(spec["columns"]) * (2*np.pi/spec["columns"]),
                             np.radians(spec["elevations_deg"]))
        self.directions = np.stack((np.cos(el)*np.cos(az), np.cos(el)*np.sin(az), np.sin(el)),axis=-1).reshape(-1,3)
        self.rings = np.repeat(np.arange(len(spec["elevations_deg"]),dtype=np.uint16),spec["columns"])
        frame = np.array(model["puck"])
        self.base_directions = self.directions @ frame[:3,:3].T
        origins = np.tile(frame[:3,3], (len(self.rings),1))
        ray = Raycast.create(parent+"/Puck", ray_origins=origins, ray_directions=self.base_directions,
                             min_range=0.0, max_range=spec["max_m"], report_hit_prim_paths=True)
        self.sensor = RaycastSensor(ray)
        self.blocked = None

    def read(self, query, rot):
        from pxr import Gf
        reading = self.sensor.get_sensor_reading()
        if not reading.is_valid or reading.ray_count != len(self.rings):
            raise RuntimeError(f"Puck 광선 수 오류 {reading.ray_count}")
        paths = np.asarray([str(p) for p in reading.hit_prim_paths])
        origin = np.asarray(reading.ray_origins_world)
        dist = np.linalg.norm(np.asarray(reading.ray_end_points_world) - origin, axis=1)
        if self.blocked is None:
            # 접힘 상태에서는 상대 자세가 일정하다. 팔/마스트가 먼저 가리는 광선을
            # 센서 최소거리 안쪽까지 조사한다. 로봇과 동시에 회전하는 마스크이다.
            blocked = []
            for start, direction in zip(origin, self.base_directions):
                hit = query.raycast_closest(tuple(start),tuple(rot.Transform(Gf.Vec3d(*direction))),1.5)
                blocked.append(hit["hit"] and str(hit["collision"]).startswith(self.own_prefix))
            self.blocked = np.asarray(blocked)
        valid = ~self.blocked & (dist >= self.spec["min_m"]) & (dist < self.spec["max_m"])
        valid &= ~np.isin(paths, ["None","/",""]) & ~np.char.startswith(paths,self.own_prefix)
        return (float(reading.time), (self.directions[valid] * dist[valid,None]).astype(np.float32),
                self.rings[valid], paths[valid])
