#!/usr/bin/env python3
"""Fetch one versioned Menagerie directory or a CC0 PBR texture set."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path
import re
import subprocess
import tempfile
from urllib.parse import quote, urlparse
import zipfile

REPO = "google-deepmind/mujoco_menagerie"
AGENT = "mujoco-skills/1.0 (https://github.com/coolbeevip/mujoco-skills; simulation)"


def fetch(url, path):
    path.parent.mkdir(parents=True, exist_ok=True)
    subprocess.run(
        [
            "curl",
            "--proto",
            "=https",
            "-fsSL",
            "--retry",
            "2",
            "--connect-timeout",
            "10",
            "--max-time",
            "120",
            "-A",
            AGENT,
            "-o",
            str(path),
            url,
        ],
        check=True,
    )


def menagerie(name, root, revision):
    api = f"https://api.github.com/repos/{REPO}"
    tree = root / "tree.json"
    if not revision:
        fetch(f"{api}/commits/main", tree)
        revision = json.loads(tree.read_bytes())["sha"]
    if not re.fullmatch("[0-9a-f]{40}", revision):
        raise ValueError("Use a full Menagerie commit SHA.")
    fetch(f"{api}/git/trees/{revision}?recursive=1", tree)
    index = json.loads(tree.read_bytes())
    tree.unlink()
    if index["truncated"]:
        raise ValueError("Incomplete Git tree. Use a local Menagerie checkout.")
    entries = [
        e
        for e in index["tree"]
        if e["type"] == "blob" and e["path"].startswith(name + "/")
    ]
    if not entries:
        raise ValueError(f"No Menagerie model directory named {name}")

    def download(entry):
        path = entry["path"]
        if ".." in Path(path).parts or entry["mode"] == "120000":
            raise ValueError(f"Unsupported repository path: {path}")
        output = root / Path(path).relative_to(name)
        try:
            fetch(
                f"https://cdn.jsdelivr.net/gh/{REPO}@{revision}/{quote(path)}", output
            )
        except subprocess.CalledProcessError:
            fetch(
                f"https://raw.githubusercontent.com/{REPO}/{revision}/{quote(path)}",
                output,
            )
        data = output.read_bytes()
        git_id = hashlib.sha1(b"blob %d\0" % len(data) + data).hexdigest()
        if git_id != entry["sha"]:
            raise ValueError(f"Git blob mismatch: {path}")

    with ThreadPoolExecutor(max_workers=4) as pool:
        list(pool.map(download, entries))
    return dict(
        revision=revision,
        source=f"https://github.com/{REPO}/tree/{revision}/{name}",
        license="See upstream model directory and README",
        notices=[e["path"] for e in entries if "license" in e["path"].lower()],
    )


def polyhaven(name, root, resolution):
    info = root / "files.json"
    fetch(f"https://api.polyhaven.com/files/{name}", info)
    files = json.loads(info.read_bytes())
    urls = {}
    for role, key in [
        ("color", "Diffuse"),
        ("roughness", "Rough"),
        ("normal", "nor_gl"),
        ("metallic", "Metallic"),
    ]:
        if key == "Metallic" and key not in files:
            continue
        options = files[key][resolution.lower()]
        fmt = "jpg" if "jpg" in options else "png"
        asset = options[fmt]
        url = asset["url"]
        if urlparse(url).hostname not in {"dl.polyhaven.org", "dl.polyhaven.com"}:
            raise ValueError(f"Unexpected Poly Haven file host: {url}")
        target = root / f"{role}.{fmt}"
        fetch(url, target)
        if target.stat().st_size != asset["size"]:
            raise ValueError(f"Incomplete texture: {url}")
        urls[role] = url
    return dict(source=f"https://polyhaven.com/a/{name}", license="CC0-1.0", urls=urls)


def ambientcg(name, root, resolution):
    stem = f"{name}_{resolution}-JPG"
    url = f"https://ambientcg.com/get?file={stem}.zip"
    archive = root / "textures.zip"
    fetch(url, archive)
    with zipfile.ZipFile(archive) as bundle:
        for role, suffix in [
            ("color", "Color"),
            ("roughness", "Roughness"),
            ("normal", "NormalGL"),
            ("metallic", "Metalness"),
        ]:
            filename = f"{stem}_{suffix}.jpg"
            if role == "metallic" and filename not in bundle.namelist():
                continue
            if bundle.getinfo(filename).file_size > 128 * 1024**2:
                raise ValueError(f"Oversized texture: {filename}")
            (root / f"{role}.jpg").write_bytes(bundle.read(filename))
    archive.unlink()
    return dict(
        source=f"https://ambientcg.com/view?id={name}", license="CC0-1.0", url=url
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("provider", choices=["polyhaven", "ambientcg", "menagerie"])
    parser.add_argument("name")
    parser.add_argument(
        "--out-dir", type=Path, required=True, help="New asset directory"
    )
    parser.add_argument(
        "--revision", help="Menagerie commit SHA (default resolves main once)"
    )
    parser.add_argument("--resolution", choices=["1K", "2K", "4K"], default="1K")
    args = parser.parse_args()
    if not re.fullmatch("[A-Za-z0-9_-]+", args.name):
        parser.error("Expected a plain asset ID or model directory name.")
    if args.revision and args.provider != "menagerie":
        parser.error("--revision only applies to Menagerie.")
    dest = args.out_dir.expanduser().absolute()
    if dest.exists():
        parser.error(f"Refusing to overwrite {dest}")
    dest.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=dest.parent) as tmp:
        root = Path(tmp) / "asset"
        if args.provider == "menagerie":
            metadata = menagerie(args.name, root, args.revision)
        else:
            provider = polyhaven if args.provider == "polyhaven" else ambientcg
            metadata = provider(args.name, root, args.resolution)
            metadata["resolution"] = args.resolution
        metadata.update(provider=args.provider, name=args.name)
        metadata["sha256"] = {
            p.relative_to(root).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in sorted(root.rglob("*"))
            if p.is_file()
        }
        (root / "source.json").write_text(json.dumps(metadata, indent=2) + "\n")
        root.rename(dest)
    print(dest / "source.json")


if __name__ == "__main__":
    main()
