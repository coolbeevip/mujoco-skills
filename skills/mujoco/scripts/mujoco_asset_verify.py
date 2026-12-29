#!/usr/bin/env python3
"""Check downloaded source manifests or fingerprint a portable MJCF package offline."""

import argparse
import hashlib
import json
import os
from pathlib import Path, PureWindowsPath
from xml.etree import ElementTree as ET


def _contained(path, root):
    if not path.resolve().is_relative_to(root):
        raise ValueError(f"Dependency outside {root}: {path}")
    if not path.is_file():
        raise FileNotFoundError(f"Missing dependency: {path}")
    return path


def _relative(name):
    if not name or PureWindowsPath(name).anchor or ":" in name or "\\" in name:
        raise ValueError(f"Expected a portable relative path: {name!r}")


def _sha256(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def verify_source(path):
    """Verify a downloader source.json against files below its own directory."""
    source = Path(path).expanduser()
    root = source.parent.resolve()
    manifest = json.loads(_contained(source, root).read_bytes())
    if not isinstance(manifest, dict) or not isinstance(manifest.get("sha256"), dict):
        raise ValueError(f"Expected a sha256 file map in {source}")
    checksums = manifest["sha256"]
    blobs = manifest.get("git_blobs", {})
    if not checksums or not isinstance(blobs, dict) or blobs.keys() - checksums.keys():
        raise ValueError(f"Empty file map or unlisted Git blobs in {source}")
    for name, expected in checksums.items():
        _relative(name)
        if ".." in Path(name).parts or Path(name).as_posix() != name:
            raise ValueError(f"Invalid package path: {name!r}")
        item = _contained(root / name, root)
        if _sha256(item) != expected:
            raise ValueError(f"SHA-256 mismatch: {item}")
        if name in blobs:
            git = hashlib.sha1(b"blob %d\0" % item.stat().st_size)
            with item.open("rb") as stream:
                hashlib.file_digest(stream, lambda: git)
            if git.hexdigest() != blobs[name]:
                raise ValueError(f"Git blob mismatch: {item}")
    return len(checksums)


def _package_root(xml):
    for folder in xml.parents:
        if (folder / ".git").exists() or (folder / "pyproject.toml").is_file():
            return folder
        if folder.name == "scenes":
            return folder.parent
    return xml.parent


def model_manifest(xml_path, *, root=None):
    """Resolve assets with MuJoCo 4 and name them relative to their shared ancestor."""
    import mujoco

    xml = Path(xml_path).expanduser().resolve()
    base = Path(root).expanduser().resolve() if root else _package_root(xml)
    _contained(xml, base)
    try:
        names = mujoco.mju_getXMLDependencies(str(xml))
    except mujoco.FatalError as exc:
        raise ValueError(f"Could not resolve {xml}: {exc}") from exc
    files = {xml}
    for name in names:
        path = Path(name)
        if not path.is_absolute():
            raise ValueError(f"Expected a local dependency: {name}")
        files.add(_contained(path, base))
    for path in files:
        if path.suffix.lower() == ".xml" or path == xml:
            for node in ET.parse(path).iter():
                for key, value in node.attrib.items():
                    if key in ("meshdir", "texturedir", "assetdir") or key.startswith("file"):
                        if value:
                            _relative(value)
    # The discovery boundary may differ between a checkout and an extracted archive.
    common = Path(os.path.commonpath([p.parent for p in files]))
    return {
        "scene": xml.relative_to(common).as_posix(),
        "sha256": {p.relative_to(common).as_posix(): _sha256(p) for p in sorted(files)},
    }


def _digest(manifest):
    return hashlib.sha256(json.dumps(manifest, sort_keys=True).encode()).hexdigest()


def model_digest(xml_path, *, root=None):
    """Return a location-independent hash for recording and replay."""
    return _digest(model_manifest(xml_path, root=root))


def _check(current, path):
    expected = json.loads(path.read_bytes())
    if not isinstance(expected, dict) or not isinstance(expected.get("sha256"), dict):
        raise ValueError(f"Expected an MJCF dependency manifest in {path}")
    if current["scene"] != expected.get("scene"):
        raise ValueError(f"Scene differs from {path}: {current['scene']}")
    before, after = expected["sha256"], current["sha256"]
    for name in sorted(before.keys() | after.keys()):
        if name not in before:
            raise ValueError(f"New dependency: {name}")
        if name not in after:
            raise ValueError(f"Removed dependency: {name}")
        if before[name] != after[name]:
            raise ValueError(f"SHA-256 mismatch: {name}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path", type=Path, help="MJCF, source.json or asset directory")
    parser.add_argument("--root", type=Path, help="Restrict XML dependencies to this project")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--write", type=Path, help="Create a new dependency manifest")
    mode.add_argument("--check", type=Path, help="Compare against an existing manifest")
    args = parser.parse_args()
    path = args.path.expanduser()
    try:
        if path.is_dir() or path.name == "source.json":
            if args.root or args.write or args.check:
                parser.error("--root, --write and --check apply only to MJCF files")
            sources = sorted(path.rglob("source.json")) if path.is_dir() else [path]
            if not sources:
                parser.error(f"No source.json under {path}")
            for source in sources:
                print(f"Verified {verify_source(source)} files: {source}")
            return
        current = model_manifest(path, root=args.root)
        if args.write:
            with args.write.expanduser().open("x", encoding="utf-8") as stream:
                json.dump(current, stream, indent=2)
                stream.write("\n")
        if args.check:
            _check(current, args.check.expanduser())
        print(f"{_digest(current)}  {current['scene']} ({len(current['sha256'])} files)")
    except (OSError, ValueError, ET.ParseError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
