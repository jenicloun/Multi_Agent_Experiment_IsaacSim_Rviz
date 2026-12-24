"""두 실행 방식이 공유하는 Isaac Sim 기본 창과 조작 막대."""
import os
import time


def visible():
    return os.environ.get("SIMULATION_HEADLESS") != "1"


def open_application():
    from isaacsim import SimulationApp

    show = visible()
    options = dict(headless=not show, disable_viewport_updates=not show, multi_gpu=False,
                   fast_shutdown=True, hide_ui=True, width=1600, height=900,
                   window_width=1440, window_height=810)
    if show:
        options["extra_args"] = ["--/app/renderer/skipWhileUnfocused=false",
                                 "--/app/window/focusOnShow=false"]
    app = SimulationApp(options)
    if show:
        import carb.settings

        settings = carb.settings.get_settings()
        for key, value in (("/app/viewport/grid/enabled", False), ("/app/viewport/displayOptions", 0),
                           ("/rtx/showLights", False), ("/rtx/post/motionblur/enabled", False),
                           ("/rtx/post/dof/enabled", False), ("/app/renderer/skipWhileUnfocused", False)):
            settings.set(key, value)
    return app


def show_workcell(stage):
    """기본 뷰포트에서 복도와 작업대 전체를 한눈에 본다."""
    from omni.kit.viewport.utility import get_active_viewport, get_active_viewport_window
    from pxr import Gf, UsdGeom

    viewport = get_active_viewport()
    window = get_active_viewport_window()
    if not viewport or not window:
        raise RuntimeError("Isaac Sim 뷰포트가 없습니다. Linux 데스크톱 연결을 확인하세요.")
    # 창의 단일 관찰 시점이다. 센서, 출력 장치나 파일 저장 기능은 연결하지 않는다.
    view = UsdGeom.Camera.Define(stage, "/WorkcellView")
    eye = Gf.Vec3d(4.1, 11.09319954646146, 10.853199546461457)
    center = Gf.Vec3d(4.1, 1.39, 1.15)
    transform = Gf.Matrix4d().SetLookAt(eye, center, Gf.Vec3d(0, 0, 1)).GetInverse()
    view.AddTransformOp().Set(transform)
    view.GetProjectionAttr().Set(UsdGeom.Tokens.perspective)
    view.GetHorizontalApertureAttr().Set(36.0)
    view.GetVerticalApertureAttr().Set(20.25)
    view.GetFocalLengthAttr().Set(52.275796)
    view.GetClippingRangeAttr().Set(Gf.Vec2f(13.0, 100.0))
    viewport.camera_path = view.GetPath()
    print("Isaac Sim 기본 창 · 복도 전체와 작업대 3개", viewport.get_texture_resolution(), flush=True)
    return window


def minutes(seconds):
    total = int(seconds)
    return f"{total//60:02d}:{total%60:02d}"


class Toolbar:
    """Isaac Sim 창 내부에서만 동작하는 재생 조작 막대."""

    def __init__(self, stage, playback=None):
        import omni.ui as ui

        self.playback = playback
        self.frame = show_workcell(stage).get_frame("workcell_controls")
        self.slider = None
        self.updating = False
        style = {
            "Button": {"background_color": 0xFF573A29, "border_radius": 5, "font_size": 15},
            "Button:hovered": {"background_color": 0xFF95552F},
            "Button:pressed": {"background_color": 0xFFB26531},
            "Label": {"color": 0xFFF5F2E9, "font_size": 15},
            "FloatSlider": {"background_color": 0xFF453224, "secondary_color": 0xFFEB9146, "border_radius": 4},
        }
        with self.frame:
            with ui.VStack(style=style):
                ui.Spacer()
                with ui.HStack(height=52):
                    ui.Spacer(width=16)
                    with ui.ZStack(width=880 if playback else 550):
                        ui.Rectangle(style={"background_color": 0xEE2C1E14, "border_radius": 9})
                        with ui.HStack(spacing=8, height=32):
                            ui.Spacer(width=9)
                            if playback:
                                self.switch = ui.Button("Pause", width=70, clicked_fn=playback.toggle)
                                ui.Button("Restart", width=72, clicked_fn=playback.restart)
                                self.slider = ui.FloatSlider(min=0, max=playback.duration, step=0.01,
                                                             width=244, format="%.1f s")
                                self.slider.model.add_value_changed_fn(self.seek)
                                self.speed = ui.Button("1x", width=52, clicked_fn=playback.faster)
                                ui.Button("Next step", width=88, clicked_fn=playback.next_step)
                            self.info = ui.Label("Preparing", alignment=ui.Alignment.CENTER)
                            ui.Spacer(width=9)
                    ui.Spacer()
                ui.Spacer(height=12)

    def seek(self, model):
        if not self.updating:
            self.playback.seek(model.as_float)

    def refresh(self):
        player = self.playback
        self.updating = True
        try:
            self.switch.text = "Pause" if player.playing else "Play"
            self.speed.text = f"{player.speed:g}x"
            self.slider.model.set_value(player.cursor)
            self.info.text = f"{minutes(player.cursor)} / {minutes(player.duration)}   {player.title}"
        finally:
            self.updating = False

    def physics(self, now, locations, validated=False):
        count = sum(place in ("box1", "box2") for place in locations.values())
        delivered = sum(locations.get(key) == "table3" for key in ("box1", "box2"))
        text = "Verified" if validated else "Physics"
        self.info.text = f"{text}    {now:6.2f} s     |     Sorted   {count}/6     |     Delivered   {delivered}/2"


def hold_final_view(app):
    if visible() and os.environ.get("EXIT_WHEN_FINISHED") != "1":
        print("작업이 끝났습니다. Isaac Sim 창을 닫으면 종료합니다.", flush=True)
        while app.is_running():
            app.update()
            time.sleep(0.025)
