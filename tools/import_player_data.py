"""Copy a closed installation's bookmarks, editions and terrain before first launch."""

import argparse
import filecmp
import os
from pathlib import Path
import shutil
import sys
import tempfile


def destination(kind, env, windows):
    if windows:
        return Path(env["LOCALAPPDATA"]) / "Passing Through" / kind
    if sys.platform == "darwin":
        folder = "Application Support" if kind == "Bible" else "Caches"
        game = Path(env["HOME"]) / "Library" / folder / "Passing Through"
        return game / kind if kind == "Bible" else game
    if kind == "Bible":
        root = env.get("XDG_DATA_HOME") or Path(env["HOME"]) / ".local/share"
        return Path(root) / "Passing Through" / kind
    root = env.get("XDG_CACHE_HOME") or Path(env["HOME"]) / ".cache"
    return Path(root) / "Passing Through"


def migrate(source, target, kind):
    if target.exists() or target.is_symlink():
        print(f"Skipped existing destination: {target}", file=sys.stderr)
        return
    database = "terrain-v1.sqlite"
    files = []
    for path in source.iterdir():
        if kind == "Bible":
            wanted = path.name == "bookmarks.json" or path.suffix == ".csv"
        else:
            wanted = path.name in (database, database+"-wal", database+"-shm", database+"-journal")
        if wanted and path.is_file() and not path.is_symlink():
            files.append(path)
    if not files or (kind == "Cache" and source / database not in files):
        raise ValueError(f"No {kind} data found in {source}")
    target.parent.mkdir(parents=True, exist_ok=True)
    if sum(f.stat().st_size for f in files) > shutil.disk_usage(target.parent).free:
        raise OSError(f"Insufficient space for {target}")
    with tempfile.TemporaryDirectory(dir=target.parent) as temp:
        staging = Path(temp) / kind
        staging.mkdir()
        for path in files:
            copy = staging / path.name
            shutil.copyfile(path, copy)
            if not filecmp.cmp(path, copy, shallow=False):
                raise OSError(f"Verification failed for {path}")
        staging.rename(target)
    print(f"Imported {len(files)} files into {target}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bible", type=Path, help="directory with bookmarks.json or edition CSVs")
    parser.add_argument("--terrain", type=Path, help="directory with terrain-v1.sqlite")
    args = parser.parse_args()
    if not (args.bible or args.terrain):
        parser.error("Provide --bible or --terrain or both")
    for kind, source in (("Bible", args.bible), ("Cache", args.terrain)):
        if source:
            try:
                migrate(source, destination(kind, os.environ, os.name == "nt"), kind)
            except (KeyError, OSError, ValueError) as error:
                parser.exit(1, f"Could not import {kind}: {error}\n")
