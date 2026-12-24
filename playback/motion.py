"""성공 실행의 위치, 회전과 실제 재생 시간을 순서대로 읽는다."""
import bisect
import json
import math
import mmap
import struct
from pathlib import Path

DIRECTORY = Path(__file__).resolve().parent
NAMES = DIRECTORY.parent / "physics" / "workcell" / "body_names.json"


class Motion:
    def __init__(self):
        self.paths = json.loads(NAMES.read_text())
        self.timeline = json.loads((DIRECTORY / "task_timeline.json").read_text())
        meta = self.timeline
        self.duration = meta["seconds"]
        self.names = meta["items"]
        self.stride = 8 + 28 * len(self.paths)
        self.times = []
        ticks = 0
        for repeat in meta["frames"]:
            if not isinstance(repeat, int) or repeat < 1:
                raise ValueError("시간표의 구간 길이 오류")
            self.times.append(ticks / meta["fps"])
            ticks += repeat
        if (ticks / meta["fps"] != self.duration or len(self.paths) != meta["bodyCount"]
                or len(set(self.paths)) != len(self.paths)):
            raise ValueError("동작 시간표와 부품 목록 불일치")
        with (DIRECTORY / "robot_motion.bin").open("rb") as data:
            self.data = mmap.mmap(data.fileno(), length=0, access=mmap.ACCESS_READ)
        if len(self.data) != self.stride * len(self.times):
            raise ValueError("동작 데이터의 크기가 시간표와 다릅니다.")
        self.sections = [self.times[part["index"]] for part in meta["chapters"]]
        self.activity_indices = [a[0] for a in meta["activities"]]
        self.prediction_indices = [p[0] for p in meta["predictions"]]

    def frame(self, seconds):
        return max(0, bisect.bisect_right(self.times, seconds) - 1)

    def simulation_time(self, index):
        return struct.unpack_from("<d", self.data, index * self.stride)[0]

    def poses(self, index):
        if index < 0 or index >= len(self.times):
            raise IndexError(index)
        offset = index * self.stride + 8
        return struct.iter_unpack("<7f", self.data[offset:offset + self.stride - 8])

    def activity(self, index):
        return self.timeline["activities"][bisect.bisect_right(self.activity_indices, index) - 1][1]

    def routes(self, index):
        return self.timeline["predictions"][bisect.bisect_right(self.prediction_indices, index) - 1][1]

    def check(self):
        start = self.simulation_time(0)
        for i in range(len(self.times)):
            if not math.isclose(self.simulation_time(i), start + i / self.timeline["fps"], abs_tol=1e-8):
                raise ValueError(f"시뮬레이션 시각 불일치 · {i}")
            for j, pose in enumerate(self.poses(i)):
                if not all(map(math.isfinite, pose)) or abs(sum(q*q for q in pose[3:]) - 1) > 0.0002:
                    raise ValueError(f"자세 데이터 오류 · {i} · {self.paths[j]}")
        phase, actions, owners, locations = self.activity(len(self.times) - 1)
        if (phase != "DONE" or actions != ["DONE"] * 3 or any(owners.values()) or
                locations != self.timeline["verified"]["locations"]):
            raise ValueError("마지막 인계 또는 분류 오류")

    def close(self):
        self.data.close()
