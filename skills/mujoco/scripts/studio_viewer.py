"""MuJoCo Studio service. Keep SDL on the main thread and step only on the sim thread."""

from concurrent.futures import Future
from pathlib import Path
import sys
import threading

import mujoco
from mujoco import mjrf
from mujoco.rendering.filament import renderer
from mujoco.studio import (
    app,
    launch_thread,
    messages,
    native_viewer,
    native_viewer_cc,
    plugin,
    sim,
    sim_history,
    step_control,
    ux,
    viewer_handle,
    viewer_protocol,
)


class WindowRenderer(renderer.Renderer):
    """Studio 4.0.0 passes an empty target for desktop views.

    The wheel's Python Renderer only accepts named readback buffers. Submit
    the two desktop views directly to the window-backed Filament context.
    """

    def __init__(self, window):
        self.window = window
        super().__init__(
            mjrf.Context(
                mjrf.ContextConfig(
                    graphics_api=mjrf.GraphicsApi.GRAPHICS_API_OPENGL,
                    native_window=window.GetNativeWindowHandle(),
                )
            )
        )

    def render(self, views):
        if any(view.target for view in views):
            return super().render(views)
        scale = self.window.GetScale()
        width = self.window.GetWidth() * scale
        height = self.window.GetHeight() * scale
        requests = []
        for view in views:
            req = mjrf.RenderRequest()
            req.scene = self.scene(view.scene)
            req.camera = self._to_mjrf_camera(view.camera)
            left, bottom, w, h = view.viewport
            req.viewport.left = int(left * width)
            req.viewport.bottom = int(bottom * height)
            req.viewport.width = int(w * width)
            req.viewport.height = int(h * height)
            for field in (
                "draw_mode",
                "post_processing",
                "reflections",
                "shadows",
                "skybox",
                "haze",
                "headlight",
                "headlight_color",
                "headlight_intensity",
            ):
                setattr(req, field, getattr(view, field))
            requests.append(req)
        self.context.wait_for_frame(self.context.render(requests, []))


class _MacFilamentResources:
    """Keep the two 4.0.0 macOS Filament bindings in distinct entity ranges.

    The wheel embeds Filament in both _studio and _render_filament. Without
    this separation, UI entities can replace meshes and camera transforms.
    Keep the reservations on the original offscreen context until shutdown.
    Neither resource model participates in the simulation or scene display.
    """

    def __init__(self, offscreen, ngeom):
        from mujoco.rendering.filament.model_scene import ModelScene

        def placeholders(count):
            boxes = '<geom type="box" size="1 1 1"/>' * count
            return mujoco.MjModel.from_xml_string(
                f"<mujoco><worldbody>{boxes}</worldbody></mujoco>"
            )

        self.offscreen = offscreen
        self.model = placeholders(max(256, ngeom + 128))
        self.resources = ModelScene(
            offscreen.context, self.model, offscreen.scene("resources")
        )
        data = mujoco.MjData(self.model)
        mujoco.mj_forward(self.model, data)
        self.resources.update(data)
        self.ui_model = placeholders(64)
        self.ui = native_viewer_cc.ModelScene(
            offscreen.context, offscreen.scene("ui"), self.ui_model
        )

    def close(self):
        del self.ui, self.resources, self.offscreen


class StudioWindow(native_viewer.NativeViewer):
    def __init__(self, config, endpoint, plugins, session, ngeom):
        super().__init__(config, endpoint, plugins=plugins)
        self.session = session
        if mujoco.__version__ == "4.0.0":
            del self._imgui_bridge
            if sys.platform == "darwin":
                self._reservation = _MacFilamentResources(self._renderer, ngeom)
            del self._renderer
            self._renderer = WindowRenderer(self._window)
            self._imgui_bridge = native_viewer_cc.ImguiBridge(
                self._renderer.context, self._renderer.scene("ux")
            )

    def close(self):
        try:
            super().close()
        finally:
            if hasattr(self, "_reservation"):
                self._reservation.close()
                del self._reservation

    def sync(self):
        super().sync()
        if self.data is not None:
            self.session.frame = (self.session.frame[0] + 1, float(self.data.time))


class StartupView(plugin.ViewerPlugin):
    def __init__(self, application, key, camera):
        self.application = application
        self.key = key
        self.camera = camera

    @messages.handler(priority=0)
    def on_model(self, event: messages.PostModelEvent):
        state = self.application.ux_state
        state.key_idx = self.key if self.key is not None else -1
        if self.camera:
            state.camera_index = ux.set_camera(
                event.model, self.viewer.camera, event.model.camera(self.camera).id
            )


class StudioSession:
    def __init__(self):
        self.clock = step_control.StepControl()
        self.frame = (0, None)

    @property
    def paused(self):
        return self.clock.step_control.get_pause_state() != sim.PauseState.UNPAUSED

    def status(self):
        count, timestamp = self.frame
        return dict(
            backend="studio",
            renderer="Filament",
            paused=self.paused,
            frames=count,
            rendered_time=timestamp,
        )

    def pause(self, paused):
        state = sim.PauseState.NORMAL_PAUSED if paused else sim.PauseState.UNPAUSED
        self.handle.dispatch(messages.RequestPauseEvent(pause_state=state))

    def reset(self, key):
        self.handle.dispatch(messages.ResetEvent(key=key))
        self.clock.step_control.force_sync()

    def step(self, count):
        was_paused = self.paused
        self.pause(True)
        model = self.handle.model
        try:
            for _ in range(count):
                if not self.handle.is_running() or self.handle.model is not model:
                    raise RuntimeError("Studio closed or changed model during step.")
                self.handle.dispatch(messages.SingleStepEvent())
                self.handle.sync()
        finally:
            if self.handle.is_running() and not was_paused:
                self.pause(False)


def run_studio(model, data, scene_path, socket_path, commands, key, args, process):
    if args.camera:
        model.camera(args.camera)  # Validate before creating a window.
    config = viewer_protocol.ViewerConfig(
        title=f"MuJoCo Studio  ·  {scene_path.parent.name} / {scene_path.name}",
        width=1320,
        height=820,
    )
    viewer_end, sim_end = launch_thread.make_thread_endpoints()
    session = StudioSession()
    application = app.App()
    plugins = [application, StartupView(application, key, args.camera)]
    window = StudioWindow(config, viewer_end, plugins, session, model.ngeom)
    stopped = threading.Event()
    result = Future()

    def simulate():
        try:
            with viewer_handle.ViewerHandle(
                sim_end, sim_plugins=[session.clock, sim_history.SimHistory()]
            ) as handle:
                session.handle = handle
                handle.set_model(model, path=str(scene_path), data=data)
                if args.paused:
                    session.pause(True)
                active_model = model
                while not stopped.is_set() and handle.is_running():
                    handle.sync()
                    if handle.model is not active_model:
                        if Path(handle.model_path).resolve() != scene_path:
                            raise RuntimeError(
                                "Scene changed. Restart the managed viewer for the new scene."
                            )
                        active_model = handle.model
                        session.reset(key)
                    process(
                        commands,
                        scene_path,
                        socket_path,
                        handle.model,
                        handle.data,
                        initial_key_id=key,
                        studio=session,
                    )
        except BaseException as exc:
            result.set_exception(exc)
        else:
            result.set_result(None)

    worker = threading.Thread(target=simulate, name="Studio simulation", daemon=True)
    worker.start()
    try:
        viewer_protocol.run_viewer_loop(window)
    finally:
        stopped.set()
        worker.join(timeout=5)
    result.result(timeout=1)
