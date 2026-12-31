#!/usr/bin/env python3
"""Restore recorded states without stepping. Optionally encode a named camera with FFmpeg."""

import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile

import mujoco as mj
import numpy as np

from mujoco_record import SPEC, baseline, header
from mujoco_render_views import resolve_scene_path


def verify(stream, expected):
    first = stream.readline()
    if not first or json.loads(first) != expected:
        raise ValueError("Recording does not match the scene, assets or MuJoCo version")
    start = stream.tell()
    digest = hashlib.sha256(first)
    count = 0
    pending = stream.readline()
    for line in stream:
        digest.update(pending)
        count += 1
        pending = line
    if not count or json.loads(pending) != dict(frames=count, sha256=digest.hexdigest()):
        raise ValueError("Incomplete or corrupt recording")
    stream.seek(start)
    return count


def read_episode(model, path, *, scene):
    """Read verified reset metadata. Older v1 recordings may lack this field."""
    with Path(path).expanduser().open("rb") as stream:
        verify(stream, header(scene, model))
        return json.loads(stream.readline()).get("episode")


def apply_equipment(model, base, changes, enabled):
    if type(enabled) is not bool or not isinstance(changes, dict) or changes.keys() - base.keys():
        raise ValueError("Invalid equipment fields")
    model.flg_surfacevel = enabled
    for name, original in base.items():
        target = getattr(model, name)
        target[:] = original
        if name not in changes:
            continue
        indices, values = map(np.asarray, changes[name])
        if (
            indices.ndim != 1
            or indices.dtype.kind not in "iu"
            or np.any(indices < 0)
            or np.any(indices >= len(target))
            or values.shape != target[indices].shape
            or values.dtype.kind not in "iuf"
            or not np.isfinite(values).all()
        ):
            raise ValueError(f"Invalid recorded {name} data")
        if name in ("geom_matid", "geom_sameframe"):
            lo, hi = (
                (-1, model.nmat) if name == "geom_matid" else (0, len(mj.mjtSameFrame.__members__))
            )
            if values.dtype.kind not in "iu" or np.any(values < lo) or np.any(values >= hi):
                raise ValueError(f"Invalid recorded {name} index")
        if name == "geom_quat" and not np.allclose(np.linalg.norm(values, axis=1), 1):
            raise ValueError("Invalid recorded rotation")
        target[indices] = values


def frames(model, data, path, *, scene, frame=None, stride=1):
    """Yield frame indices. Consume the updated model and data before advancing."""
    if stride < 1 or (frame is not None and frame < 0):
        raise ValueError("Require a positive stride and a nonnegative frame")
    expected = header(scene, model)
    with Path(path).expanduser().open("rb") as stream:
        count = verify(stream, expected)
        if frame is not None and frame >= count:
            raise IndexError(f"Frame {frame} outside recording of {count} frames")
        base = baseline(scene)
        previous = -np.inf
        for i in range(count):
            line = stream.readline()
            if (frame is not None and i != frame) or (frame is None and i % stride):
                continue
            item = json.loads(line)
            state = np.asarray(item["state"], dtype=float)
            if state.shape != (expected["size"],) or not np.isfinite(state).all():
                raise ValueError(f"Invalid integration state at frame {i}")
            apply_equipment(model, base, item["changes"], item["surfacevel"])
            mj.mj_setState(model, data, state, SPEC)
            if data.time != item["time_s"] or not data.time > previous:
                raise ValueError(f"Invalid timestamp at frame {i}")
            previous = data.time
            mj.mj_forward(model, data)
            if data.warning.number.any() or not np.isfinite(data.xpos).all():
                raise ValueError(f"Invalid restored state at frame {i}")
            yield i
            if frame is not None:
                return


def restore_frame(model, data, path, frame, *, scene):
    for _ in frames(model, data, path, scene=scene, frame=frame):
        pass


def encode(model, data, sequence, camera, width, height, output):
    from mujoco_camera_check import make_renderer, options

    if min(width, height) <= 0 or width % 2 or height % 2:
        raise ValueError("MP4 requires positive even dimensions")
    if output.exists():
        raise FileExistsError(output)
    model.camera(camera)
    opt = options((0, 1, 2))
    output.parent.mkdir(parents=True, exist_ok=True)
    with (
        tempfile.TemporaryDirectory(dir=output.parent) as tmp,
        make_renderer(model, width, height) as renderer,
    ):
        target = Path(tmp) / "video.mp4"

        def image():
            renderer.update_scene(data, camera=camera, scene_option=opt)
            return renderer.render().tobytes()

        next(sequence)
        start, first = data.time, image()
        if next(sequence, None) is None:
            raise ValueError("MP4 requires at least two frames")
        dt = data.time - start
        command = [
            "ffmpeg",
            "-v",
            "error",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "rgb24",
            "-s",
            f"{width}x{height}",
            "-framerate",
            str(1 / dt),
            "-i",
            "-",
            "-c:v",
            "libx264",
            "-pix_fmt",
            "yuv420p",
            str(target),
        ]
        with subprocess.Popen(command, stdin=subprocess.PIPE) as ffmpeg:
            ffmpeg.stdin.write(first)
            ffmpeg.stdin.write(image())
            previous = data.time
            for _ in sequence:
                if not np.isclose(data.time - previous, dt, atol=1e-10, rtol=1e-8):
                    raise ValueError(
                        "Video needs uniform timestamps. Choose a stride dividing total steps."
                    )
                previous = data.time
                ffmpeg.stdin.write(image())
        if ffmpeg.returncode:
            raise RuntimeError("FFmpeg failed")
        output.hardlink_to(target)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene")
    parser.add_argument("recording", type=Path)
    parser.add_argument("--frame", type=int)
    parser.add_argument("--episode", action="store_true", help="Print verified episode metadata only")
    parser.add_argument("--video", type=Path, help="New MP4 path for uniformly spaced samples")
    parser.add_argument("--camera")
    parser.add_argument("--width", type=int, default=960)
    parser.add_argument("--height", type=int, default=540)
    args = parser.parse_args()
    if bool(args.video) != bool(args.camera) or (args.video and args.frame is not None):
        parser.error("Use --video and --camera together without --frame")
    scene = resolve_scene_path(args.scene)
    model = mj.MjModel.from_xml_path(str(scene))
    if args.episode:
        if args.frame is not None or args.video:
            parser.error("Use --episode alone without --video or --frame")
        print(json.dumps(read_episode(model, args.recording, scene=scene), indent=2))
        return
    data = mj.MjData(model)
    sequence = frames(model, data, args.recording, scene=scene, frame=args.frame)
    if args.video:
        encode(model, data, sequence, args.camera, args.width, args.height, args.video)
        print(f"Saved {args.video}")
    else:
        for i in sequence:
            pass
        print(f"Restored through frame {i} at {data.time:.6f} s")


if __name__ == "__main__":
    main()
