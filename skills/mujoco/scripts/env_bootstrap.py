#!/usr/bin/env python3
"""Environment checks and auto-install helpers for MuJoCo control scripts."""

from __future__ import annotations

import importlib.util
import os
from pathlib import Path
import shutil
import subprocess
import sys


REQUIRED_PACKAGES = [
    ("mujoco", "mujoco"),
]


def studio_candidates():
    """Prefer this environment, then a Studio installation on PATH or in pyenv."""
    override = os.getenv("MUJOCO_STUDIO_PYTHON")
    if override:
        yield Path(override).expanduser()
        return
    yield Path(sys.executable)
    studio = shutil.which("mujoco-studio")
    if studio:
        yield Path(studio).with_name("python3")
    pyenv = shutil.which("pyenv")
    if pyenv:
        versions = subprocess.run(
            [pyenv, "whence", "mujoco-studio"], capture_output=True, text=True
        ).stdout.splitlines()
        for version in reversed(versions):
            result = subprocess.run(
                [pyenv, "which", "python3"],
                env=dict(os.environ, PYENV_VERSION=version),
                capture_output=True,
                text=True,
            )
            if result.returncode == 0:
                yield Path(result.stdout.strip())


def select_viewer(backend: str) -> str:
    """Re-exec only this interactive service. Never change pyenv or pip settings."""
    if backend == "classic":
        return backend
    if os.environ.pop("_MUJOCO_STUDIO_SELECTED", None):
        return "studio"
    probe = (
        "import sys, mujoco; from importlib.metadata import version; "
        "from mujoco.studio import app, native_viewer, viewer_handle, step_control; "
        "sys.exit(not (mujoco.__version__.startswith('4.') and "
        "version('mujoco-studio') == mujoco.__version__))"
    )
    env = os.environ.copy()
    for key in ("MJPYTHON_BIN", "MJPYTHON_LIBPYTHON", "MUJOCO_VIEWER_UNDER_MJPYTHON"):
        env.pop(key, None)
    for python in dict.fromkeys(studio_candidates()):
        if not python.is_file():
            continue
        try:
            check = subprocess.run(
                [str(python), "-c", probe], env=env, capture_output=True, timeout=10
            )
        except (OSError, subprocess.TimeoutExpired):
            continue
        if check.returncode:
            continue
        if python == Path(sys.executable) and not os.getenv("MJPYTHON_BIN"):
            return "studio"
        env["_MUJOCO_STUDIO_SELECTED"] = "1"
        os.execve(python, [str(python), *sys.argv], env)
    message = (
        "MuJoCo Studio 4.x Python runtime unavailable. Set MUJOCO_STUDIO_PYTHON "
        "to a Python executable with matching mujoco and mujoco-studio packages."
    )
    if backend == "studio" or os.getenv("MUJOCO_STUDIO_PYTHON"):
        raise RuntimeError(message)
    print(message + " Falling back to classic Viewer.", file=sys.stderr)
    return "classic"


def has_command(name: str) -> bool:
    return shutil.which(name) is not None


def has_module(module_name: str) -> bool:
    return importlib.util.find_spec(module_name) is not None


def install_with_pip(package_name: str) -> None:
    subprocess.check_call([sys.executable, "-m", "pip", "install", package_name])


def ensure_environment(auto_install: bool = True) -> None:
    if not has_command("python3") and sys.executable == "":
        raise RuntimeError("Python 3 is not available.")

    missing = [
        package
        for module_name, package in REQUIRED_PACKAGES
        if not has_module(module_name)
    ]
    if not missing:
        return

    if not auto_install:
        raise RuntimeError(
            "Missing required Python packages: "
            + ", ".join(missing)
            + ". Install them before running MuJoCo control scripts."
        )

    for package_name in missing:
        print(f"[bootstrap] Installing missing package: {package_name}")
        install_with_pip(package_name)
