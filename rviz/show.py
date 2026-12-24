"""ROS 2 Jazzy의 RViz에 장면과 예측 경로만 보낸다. 제어 토픽은 만들지 않는다."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import rclpy
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "playback")]
from motion import Motion
from parts import unpack


class Display:
    def __init__(self, folder):
        self.parts = MarkerArray()
        self.walls = MarkerArray()
        self.dynamic = []
        self.routes = MarkerArray()
        for index, part in enumerate(unpack(folder)):
            item = Marker()
            item.header.frame_id = "map"
            item.ns = "workcell"
            item.id = index
            item.type = Marker.MESH_RESOURCE
            item.mesh_resource = (folder / part["file"]).as_uri()
            item.mesh_use_embedded_materials = False
            item.pose.orientation.w = 1.0
            item.scale.x = item.scale.y = item.scale.z = 1.0
            red, green, blue = part["color"]
            item.color.r, item.color.g, item.color.b, item.color.a = red/255., green/255., blue/255., 1.
            target = self.walls if part["wall"] else self.parts
            target.markers.append(item)
            if part["frame"] >= 0:
                self.dynamic.append((part["frame"], item.pose))
        for index, color in enumerate(((.03, .23, .64), (.84, .29, .02))):
            line = Marker()
            line.header.frame_id = "map"
            line.ns = ("husky", "jackal")[index]
            line.id = index
            line.type = Marker.LINE_STRIP
            line.scale.x = .065
            line.color.r, line.color.g, line.color.b = color
            line.color.a = 1.0
            line.pose.orientation.w = 1.0
            self.routes.markers.append(line)

    def update(self, poses, routes):
        for index, pose in self.dynamic:
            p, q = pose.position, pose.orientation
            p.x, p.y, p.z, q.x, q.y, q.z, q.w = poses[index]
        for item, points in zip(self.routes.markers, routes):
            item.action = Marker.ADD if len(points) >= 2 else Marker.DELETE
            item.points = [Point(x=float(x), y=float(y), z=.012) for x, y, *_ in points]


def dispatch(node, display, viewer, args, motion):
    parts = node.create_publisher(MarkerArray, "/packing/parts", 2)
    walls = node.create_publisher(MarkerArray, "/packing/walls", 2)
    routes = node.create_publisher(MarkerArray, "/packing/routes", 2)
    live_source = Path(os.environ.get("SIMULATION_STATE", "/workcell/state")) / "current_state.json"
    startup = time.monotonic()
    while rclpy.ok() and not parts.get_subscription_count():
        if viewer.poll() is not None:
            raise RuntimeError("RViz가 데이터를 받기 전에 종료됐습니다.")
        if time.monotonic() - startup > 90:
            raise RuntimeError("RViz의 장면 토픽 연결 시간이 초과됐습니다.")
        rclpy.spin_once(node, timeout_sec=.05)
    start = time.monotonic()
    previous = None
    last_report = None
    last_static = 0.
    first_finished = None
    print("RViz 연결 완료 · map 좌표계", flush=True)
    while rclpy.ok() and viewer.poll() is None:
        now = time.monotonic()
        if args.mode == "live":
            try:
                current = json.loads(live_source.read_text())
            except FileNotFoundError:
                current = {}
            if current.get("phase") == "FAILED":
                raise RuntimeError(current["error"])
            if "poses" not in current:
                if last_report != "waiting":
                    print("Isaac Sim 물리 실행의 현재 상태를 기다립니다.", flush=True)
                    last_report = "waiting"
                rclpy.spin_once(node, timeout_sec=.2)
                continue
            key, poses, paths = current["updated"], current["poses"], current["routes"]
            done = current["phase"] == "DONE"
            phase = current["phase"]
        else:
            elapsed = min(motion.duration, (now - start)*args.speed)
            key = motion.frame(elapsed)
            poses, paths = tuple(motion.poses(key)), motion.routes(key)
            done = elapsed >= motion.duration
            phase = motion.activity(key)[0]
        if phase != last_report:
            print("상태", phase, flush=True)
            last_report = phase
        if previous != key or now-last_static > .5:
            display.update(poses, paths)
            parts.publish(display.parts)
            routes.publish(display.routes)
            previous = key
        if now - last_static > .5:
            if walls.get_subscription_count():
                walls.publish(display.walls)
            last_static = now
        if done and args.exit_when_finished:
            if first_finished is None:
                first_finished = now
            if now - first_finished > .8:
                return
        elif not done:
            first_finished = None
        rclpy.spin_once(node, timeout_sec=0.)
        time.sleep(max(0., 1/30 - (time.monotonic() - now)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", nargs="?", choices=("playback", "live"), default="playback")
    parser.add_argument("--speed", type=float, choices=(.5, 1, 2, 4, 8), default=1.)
    parser.add_argument("--exit-when-finished", action="store_true")
    args = parser.parse_args()
    if args.mode == "live" and args.speed != 1:
        parser.error("실시간 표시는 Isaac Sim의 물리 시각을 따릅니다.")
    motion = Motion()
    try:
        with tempfile.TemporaryDirectory(prefix="workcell_parts_") as directory:
            display = Display(Path(directory))
            rclpy.init(args=[])
            node = rclpy.create_node("packing_display")
            viewer = subprocess.Popen(["rviz2", "-d", str(HERE / "workcell.rviz")])
            try:
                dispatch(node, display, viewer, args, motion)
            finally:
                if viewer.poll() is None:
                    viewer.terminate()
                    try:
                        viewer.wait(8)
                    except subprocess.TimeoutExpired:
                        viewer.kill()
                        viewer.wait()
                node.destroy_node()
                rclpy.try_shutdown()
    finally:
        motion.close()


if __name__ == "__main__":
    main()
