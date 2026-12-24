"""Isaac Sim 창에서 검증된 포장 임무를 3차원으로 재생한다."""
import bisect
import os
from pathlib import Path
import sys
import time
import traceback

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
from motion import Motion
from desktop import Toolbar, open_application, visible

LABELS = ("Start", "Panda handoff", "Piper handoff", "Sorting",
          "Box 1", "Stacking", "Box 2", "Delivery")


class Player:
    def __init__(self, motion):
        self.motion = motion
        self.duration = motion.duration
        self.playing = True
        self.cursor = 0.0
        self.speed = float(os.environ.get("PLAYBACK_SPEED", "1"))
        if self.speed not in (0.5, 1, 2, 4, 8):
            raise ValueError("재생 배속은 0.5, 1, 2, 4, 8 중 하나여야 합니다.")
        self.last = time.monotonic()

    @property
    def title(self):
        if self.cursor >= self.duration:
            return "Complete"
        return LABELS[bisect.bisect_right(self.motion.sections, self.cursor) - 1]

    def toggle(self):
        if self.cursor >= self.duration:
            self.restart()
            return
        self.playing = not self.playing
        self.last = time.monotonic()

    def seek(self, seconds):
        self.cursor = max(0., min(float(seconds), self.duration))
        self.last = time.monotonic()
        if self.cursor == self.duration:
            self.playing = False

    def restart(self):
        self.seek(0)
        self.playing = True

    def next_step(self):
        later = bisect.bisect_right(self.motion.sections, self.cursor + 0.1)
        self.seek(self.motion.sections[later % len(self.motion.sections)])

    def faster(self):
        speeds = (0.5, 1, 2, 4, 8)
        self.speed = speeds[(speeds.index(self.speed) + 1) % len(speeds)]
        self.last = time.monotonic()

    def advance(self):
        now = time.monotonic()
        if self.playing:
            self.cursor = min(self.duration, self.cursor + (now - self.last)*self.speed)
            if self.cursor >= self.duration:
                self.playing = False
        self.last = now
        return self.motion.frame(self.cursor)


class Scene:
    def __init__(self, stage, motion):
        from pxr import Usd, UsdGeom, UsdPhysics

        self.stage, self.motion = stage, motion
        source = Usd.Stage.Open(str(HERE / "workcell_scene.usdc"))
        # Kit은 기본 창에 자체 표시 노드를 생성한다. 배포된 장면만 독립적으로 검사한다.
        if not source or any(p.HasAPI(UsdPhysics.RigidBodyAPI) or
                             p.GetTypeName() in ("Camera", "OmniGraph", "RenderProduct")
                             for p in source.Traverse()):
            raise ValueError("재생용 장면에 지원하지 않는 노드가 있습니다.")
        stage.GetRootLayer().subLayerPaths.append(source.GetRootLayer().identifier)
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.)
        self.ops = []
        for name in motion.paths:
            prim = stage.GetPrimAtPath(name)
            if not prim:
                raise ValueError("장면에서 부품을 찾을 수 없습니다. " + name)
            node = UsdGeom.Xformable(prim)
            self.ops.append(node.MakeMatrixXform())
            node.SetResetXformStack(True)
        self.index = -1

    def set_frame(self, index):
        if self.index == index:
            return
        from pxr import Gf, Sdf
        with Sdf.ChangeBlock():
            for op, (x, y, z, i, j, k, w) in zip(self.ops, self.motion.poses(index), strict=True):
                rotation = Gf.Quatd(w, i, j, k).GetNormalized()
                matrix = Gf.Matrix4d(1.).SetRotate(rotation).SetTranslateOnly(Gf.Vec3d(x, y, z))
                op.Set(matrix)
        self.index = index

    def check_frame(self, index):
        from pxr import UsdGeom
        cache = UsdGeom.XformCache()
        for name, pose in zip(self.motion.paths, self.motion.poses(index), strict=True):
            actual = cache.GetLocalToWorldTransform(self.stage.GetPrimAtPath(name))
            xyz, orientation = actual.ExtractTranslation(), actual.ExtractRotationQuat()
            q = (*orientation.GetImaginary(), orientation.GetReal())
            if (any(abs(a-b)>1e-6 for a,b in zip(xyz,pose[:3])) or
                    abs(abs(sum(a*b for a,b in zip(q,pose[3:]))) - 1) > 1e-5):
                raise ValueError(f"재생 시각과 실제 장면이 다릅니다. {index} · {name}")


def run(app, motion):
    import omni.usd

    player = Player(motion)
    scene = Scene(omni.usd.get_context().get_stage(), motion)
    scene.set_frame(0)
    for _ in range(6):
        app.update()
    toolbar = Toolbar(scene.stage, player) if visible() else None
    if toolbar:
        toolbar.refresh()
    for _ in range(12):
        app.update()
    scene.check_frame(0)
    print(f"재생 준비 완료 · {len(motion.paths)}개 강체 · {len(motion.times):,}개 시점 · {motion.duration:.1f}초", flush=True)
    previous = None
    player.restart()
    while app.is_running():
        index = player.advance()
        scene.set_frame(index)
        title = player.title
        if previous != title:
            scene.check_frame(index)
            chapter = motion.timeline["chapters"][bisect.bisect_right(motion.sections, player.cursor) - 1]
            note = chapter["title"] if title != "Complete" else "재생 완료"
            print(f"{player.cursor:7.2f}초 · {note} · 물리 시각 {motion.simulation_time(index):.3f}초", flush=True)
            previous = title
        if toolbar:
            toolbar.refresh()
        app.update()
        if player.cursor >= player.duration and (not visible() or os.getenv("EXIT_WHEN_FINISHED") == "1"):
            scene.check_frame(len(motion.times)-1)
            break
        time.sleep(0.002 if player.playing else 0.025)


def main():
    motion = Motion()
    app = open_application()
    status = 0
    try:
        run(app, motion)
    except Exception:
        traceback.print_exc()
        status = 1
    finally:
        motion.close()
        app.close(exit_code=status)
    return status


if __name__ == "__main__":
    sys.exit(main())
