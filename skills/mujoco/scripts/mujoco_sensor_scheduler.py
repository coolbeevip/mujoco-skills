"""Sample named cameras on the simulation clock without driving the physics loop."""

import math

import mujoco as mj

from mujoco_camera_check import instance_ids, make_renderer, options


class CameraScheduler:
    """One cache and one lazy renderer per simulation. Call reset after every reset."""

    def __init__(self, model, cameras, *, width=640, height=480, groups=(0, 1, 2)):
        if min(width, height) <= 0:
            raise ValueError("Camera dimensions must be positive")
        self.model = model
        self.width, self.height = width, height
        self.opt = options(groups)
        self.streams = {}
        for name, spec in cameras.items():
            if not name or not isinstance(spec, dict):
                raise ValueError("Each camera needs a name and settings")
            model.camera(name)
            modes = ("rgb", "depth", "segmentation")
            if spec.keys() - {"fps", *modes} or any(
                type(spec[k]) is not bool for k in modes if k in spec
            ):
                raise ValueError(f"Invalid camera settings for {name}")
            fps = spec.get("fps")
            if (
                type(fps) not in (int, float)
                or not math.isfinite(fps)
                or not 0 < fps <= 1 / model.opt.timestep
            ):
                raise ValueError(f"Invalid fps for {name}: use (0, physics Hz]")
            selected = [k for k in modes if spec.get(k, k == "rgb")]
            if not selected:
                raise ValueError(f"No channels enabled for {name}")
            self.streams[name] = fps, selected
        self.renderer = None
        self.scratch = None
        self.reset()

    def reset(self):
        self.origin = self.last = None
        self.next_frame = dict.fromkeys(self.streams, 0)
        self.latest = {}

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None

    def sample(self, data):
        """Return fresh frames only. Read latest for the last sample of each stream."""
        now = float(data.time)
        if not math.isfinite(now) or (self.last is not None and now < self.last):
            raise ValueError("Expected finite monotonic simulation time. Call reset after reset.")
        if self.origin is None:
            self.origin = now
        self.last = now
        fresh = {}
        for name, (fps, modes) in self.streams.items():
            # Anchor deadlines to the first sample, even when Hz does not divide physics Hz.
            index = math.floor((now - self.origin) * fps + 1e-8)
            if index < self.next_frame[name]:
                continue
            if self.renderer is None:
                self.scratch = mj.MjData(self.model)
                self.renderer = make_renderer(self.model, self.width, self.height)
            if not fresh:
                # mj_step can leave world transforms at the preceding time.
                mj.mj_copyData(self.scratch, self.model, data)
                mj.mj_fwdPosition(self.model, self.scratch)
            fresh[name] = self._capture(name, modes, now)
            self.latest[name] = fresh[name]
            self.next_frame[name] = index + 1
        return fresh

    def _capture(self, name, modes, now):
        renderer = self.renderer
        renderer.update_scene(self.scratch, camera=name, scene_option=self.opt)
        frame = {"time_s": now}
        if "rgb" in modes:
            frame["rgb"] = renderer.render().copy()
        if "depth" in modes:
            renderer.enable_depth_rendering()
            try:
                frame["depth_m"] = renderer.render().copy()
            finally:
                renderer.disable_depth_rendering()
        if "segmentation" in modes:
            renderer.enable_segmentation_rendering()
            try:
                frame["geom"], frame["body"] = instance_ids(self.model, renderer.render())
            finally:
                renderer.disable_segmentation_rendering()
        return frame
