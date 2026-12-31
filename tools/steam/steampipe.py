"""Verify extracted native depots and prepare SteamPipe scripts. Never contacts Steam."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import sys

PACKAGE = "PassingThrough"
APP = "Passing Through"
EXECUTABLES = {
    "windows": f"bin/{PACKAGE}.exe",
    "linux": f"bin/{PACKAGE}",
    "macos": f"{APP}.app/Contents/MacOS/{PACKAGE}",
}
LAUNCH = dict(EXECUTABLES, macos=f"{APP}.app")
EXCLUDE = ("steam_appid.txt", "*.pdb", "*.log", "*.cfg", "*.dyno", "*.sqlite*", ".DS_Store")


def digest(path):
    result = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            result.update(chunk)
    return result.hexdigest()


def inventory(content, platform):
    exe = content / EXECUTABLES[platform]
    if not exe.is_file():
        raise ValueError(f"Missing executable {exe}")
    if platform != "windows" and os.name != "nt" and not os.access(exe, os.X_OK):
        raise ValueError(f"Lost executable permission on {exe}. Extract with tar.")
    files = {}
    seen = set()
    for path in sorted(content.rglob("*")):
        name = path.relative_to(content).as_posix()
        if path.is_symlink() or name.casefold() in seen:
            raise ValueError(f"Symlink or case collision in depot: {name}")
        seen.add(name.casefold())
        if path.is_dir():
            continue
        if not path.is_file() or any(Path(name.lower()).match(pattern.lower()) for pattern in EXCLUDE):
            raise ValueError(f"Unexpected depot file: {name}")
        files[name] = digest(path)
    return files


def verify(root):
    content = root / "content"
    platforms = sorted(path.name for path in content.iterdir())
    if not platforms or not set(platforms) <= EXECUTABLES.keys() or content.is_symlink():
        raise ValueError("Expected native depot folders under content/")
    release = None
    for platform in platforms:
        directory = content / platform
        manifest = json.loads((root / "manifests" / f"{platform}.json").read_text(encoding="utf-8"))
        if directory.is_symlink() or manifest["platform"] != platform:
            raise ValueError(f"Invalid content directory for {platform}")
        version, edition = manifest["version"], manifest["edition"]
        if not re.fullmatch(r"[0-9]+\.[0-9]+\.[0-9]+", version) or edition != "workshop":
            raise ValueError("Invalid version or edition")
        if release and release != (version, edition):
            raise ValueError("Do not mix versions or editions in one Steam build")
        release = version, edition
        files = inventory(directory, platform)
        if files != manifest["files"]:
            raise ValueError(f"{platform} depot changed. Extract into a clean directory.")
        print(f"{platform}: {len(files)} files verified. Steam launch path: {LAUNCH[platform]}")
    return platforms, release


def steam_id(value):
    if not re.fullmatch("[1-9][0-9]{0,9}", value) or int(value) > 4294967295:
        raise argparse.ArgumentTypeError("Expected a positive numeric Steam ID")
    return value


def depot_script(platform, depot_id):
    exclusions = "".join(f'    "FileExclusion" "{pattern}"\n' for pattern in EXCLUDE)
    return f'''"DepotBuild"
{{
    "DepotID" "{depot_id}"
    "ContentRoot" "../content/{platform}"
    "FileMapping"
    {{
        "LocalPath" "*"
        "DepotPath" "."
        "Recursive" "1"
    }}
{exclusions}}}
'''


def app_script(release, app_id, depots, preview):
    refs = "".join(f'        "{value}" "depot_{key}.vdf"\n' for key, value in depots.items())
    return f'''"AppBuild"
{{
    "AppID" "{app_id}"
    "Desc" "{APP} {release[0]} {release[1]}"
    "ContentRoot" "../content"
    "BuildOutput" "../output"
    "Preview" "{int(preview)}"
    "Depots"
    {{
{refs}    }}
}}
'''


def prepare(root, argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--app-id", type=steam_id)
    for platform in EXECUTABLES:
        parser.add_argument("--" + platform, type=steam_id, help="Assigned depot ID")
    parser.add_argument("--with-upload", action="store_true", help="Write a non-preview script instead")
    args = parser.parse_args(argv)
    platforms, release = verify(root)
    depots = {key: getattr(args, key) for key in EXECUTABLES if getattr(args, key)}
    if not (args.app_id or depots or args.with_upload):
        return
    if not args.app_id or set(depots) != set(platforms) or len(set(depots.values())) != len(depots):
        parser.error("Provide --app-id and one distinct depot ID per extracted platform")
    # Keep previews separate from upload scripts, including across repeated invocations.
    scripts = root / ("upload" if args.with_upload else "preview")
    scripts.mkdir(exist_ok=True)
    (root / "output").mkdir(exist_ok=True)
    for key, value in depots.items():
        (scripts / f"depot_{key}.vdf").write_text(depot_script(key, value), encoding="utf-8")
    app = scripts / "app_build.vdf"
    app.write_text(app_script(release, args.app_id, depots, not args.with_upload), encoding="utf-8")
    print(f"Prepared {app}. No upload or branch change performed.")


if __name__ == "__main__":
    try:
        prepare(Path(__file__).resolve().parent, sys.argv[1:])
    except (OSError, ValueError, KeyError) as error:
        sys.exit(f"Steam depot check failed: {error}")
