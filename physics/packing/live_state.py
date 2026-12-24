"""화면에는 가장 최근의 물리 상태만 전달한다. 제어 입력은 받지 않는다."""
import json
import time
from path_display import RouteLayer
from map_release import atomic
from runtime import WORKCELL, state_path


class LiveState(RouteLayer):
    def __init__(self, scene):
        super().__init__()
        from omni.physx import get_physx_interface
        self.engine = get_physx_interface()
        self.paths = json.loads((WORKCELL / "body_names.json").read_text())
        self.last_action = None

    def emit(self, scene, index, reason, command, leg):
        # 변경된 경로는 다음 물리 상태와 함께 교체한다.
        pass

    def update_screen(self, scene, step, final=False):
        poses = []
        for path in self.paths:
            rigid = self.engine.get_rigidbody_transformation(path)
            if not rigid["ret_val"]:
                raise RuntimeError(f"물리 엔진에서 자세를 읽을 수 없습니다. {path}")
            poses.append([*rigid["position"], *rigid["rotation"]])
        actions = tuple(scene.actions)
        if actions != self.last_action:
            print(f"{scene.now:7.2f} s   " + "  |  ".join(actions), flush=True)
            self.last_action = actions
        state = dict(phase="VERIFYING" if final else scene.phase, step=step, seconds=scene.now,
                     updated=time.time(), poses=poses, actions=actions, locations=scene.location,
                     owners=scene.owner, routes=self.shown)
        atomic(state_path(), state)
