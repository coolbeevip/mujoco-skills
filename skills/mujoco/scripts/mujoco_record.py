#!/usr/bin/env python3
"""Record timestamped MuJoCo integration state and changing equipment in JSON Lines."""

import argparse
import hashlib
import json
from pathlib import Path
import tempfile

import mujoco as mj
import numpy as np

from mujoco_acceptance import configure
from mujoco_asset_verify import model_digest
from mujoco_render_views import resolve_keyframe_id, resolve_scene_path


SPEC = mj.mjtState.mjSTATE_INTEGRATION
EQUIPMENT = ("geom_surfacevel", "geom_quat", "geom_sameframe", "geom_matid", "geom_rgba")


def header(scene, model):
    return dict(
        format="mujoco-record-v1",
        mujoco=mj.__version__,
        scene_sha256=model_digest(scene),
        state_spec=int(SPEC),
        size=mj.mj_stateSize(model, SPEC),
        ngeom=model.ngeom,
        timestep_s=float(model.opt.timestep),
    )


def baseline(scene):
    """Compare with the XML defaults even if a controller already changed the model."""
    original = mj.MjModel.from_xml_path(str(scene))
    return {name: getattr(original, name).copy() for name in EQUIPMENT}


def episode_metadata(seed=None, keyframe=None, metadata=None):
    """Snapshot reset provenance without seeding or modifying the simulation."""
    if isinstance(seed, np.integer):
        seed = int(seed)
    if seed is not None and (type(seed) is not int or seed < 0):
        raise ValueError("Use a nonnegative episode seed or None")
    if keyframe is not None and (not isinstance(keyframe, str) or not keyframe.strip()):
        raise ValueError("Expected a keyframe name or None")
    if metadata is None:
        metadata = {}
    if not isinstance(metadata, dict) or metadata.keys() & {"seed", "keyframe"}:
        raise ValueError("Use a JSON object and pass seed and keyframe separately")
    return json.loads(json.dumps(dict(metadata, seed=seed, keyframe=keyframe), allow_nan=False))


class Recorder:
    """Use as a context manager inside a synchronous scene controller."""

    def __init__(self, scene, model, path, *, seed=None, keyframe=None, metadata=None):
        self.episode = episode_metadata(seed, keyframe, metadata)
        self.path = Path(path).expanduser()
        self.model = model
        self.meta = header(scene, model)
        self.base = baseline(scene)
        self.state = np.empty(self.meta["size"])
        self.last = -np.inf
        self.count = 0
        self.digest = hashlib.sha256()

    def _write(self, item):
        line = (json.dumps(item, allow_nan=False, separators=(",", ":")) + "\n").encode()
        self.stream.write(line)
        self.digest.update(line)

    def __enter__(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        if self.path.exists():
            raise FileExistsError(self.path)
        self.stream = tempfile.NamedTemporaryFile(dir=self.path.parent, delete=False)
        self._write(self.meta)
        return self

    def capture(self, data):
        if not data.time > self.last:
            raise ValueError("Capture times must strictly increase")
        if data.warning.number.any():
            raise FloatingPointError(f"MuJoCo warnings at {data.time}s: {data.warning.number}")
        mj.mj_getState(self.model, data, self.state, SPEC)
        changes = {}
        for name, base in self.base.items():
            values = getattr(self.model, name)
            diff = values != base
            ids = np.flatnonzero(diff if diff.ndim == 1 else diff.any(axis=1))
            if ids.size:
                changes[name] = [ids.tolist(), values[ids].tolist()]
        frame = dict(
            time_s=data.time,
            state=self.state.tolist(),
            changes=changes,
            surfacevel=bool(self.model.flg_surfacevel),
        )
        if not self.count:
            # The strict v1 header stays unchanged. Older readers ignore extra frame fields.
            frame["episode"] = self.episode
        self._write(frame)
        self.last = data.time
        self.count += 1

    def __exit__(self, exc_type, exc, traceback):
        temp = Path(self.stream.name)
        try:
            with self.stream:
                if exc_type is not None:
                    return
                if not self.count:
                    raise ValueError("Recording has no frames")
                self._write(dict(frames=self.count, sha256=self.digest.hexdigest()))
            # Publish a complete file without replacing an earlier run.
            self.path.hardlink_to(temp)
        finally:
            temp.unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene")
    parser.add_argument("--key")
    parser.add_argument(
        "--seed", type=int, help="Record the seed used by the caller (no reseeding)"
    )
    parser.add_argument(
        "--metadata", type=Path, help="JSON object with sampled parameters and provenance"
    )
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--steps", type=int, default=500)
    mode.add_argument("--plan", type=Path, help="Apply acceptance plan commands only")
    parser.add_argument("--stride", type=int, default=10, help="Physics steps per capture")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    scene = resolve_scene_path(args.scene)
    model = mj.MjModel.from_xml_path(str(scene))
    data = mj.MjData(model)
    key = resolve_keyframe_id(mj, model, args.key)
    if key is not None:
        mj.mj_resetDataKeyframe(model, data, key)
    stages = json.loads(args.plan.read_text())["stages"] if args.plan else [{"steps": args.steps}]
    if not stages or args.stride <= 0:
        parser.error("Provide nonempty stages and a positive stride")
    step = 0
    metadata = json.loads(args.metadata.read_text()) if args.metadata else {}
    keyframe = (model.key(key).name or str(key)) if key is not None else None
    with Recorder(
        scene, model, args.out, seed=args.seed, keyframe=keyframe, metadata=metadata
    ) as recorder:
        for stage in stages:
            configure(model, data, stage)
            for _ in range(stage["steps"]):
                if step % args.stride == 0:
                    recorder.capture(data)
                mj.mj_step(model, data)
                step += 1
        recorder.capture(data)
    print(f"Recorded {recorder.count} frames through {data.time:.6f} s in {args.out}")


if __name__ == "__main__":
    main()
