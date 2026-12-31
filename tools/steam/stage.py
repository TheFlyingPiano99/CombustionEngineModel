"""Build one OS-specific SteamPipe kit from a fresh CMake Runtime install."""
from pathlib import Path
from tempfile import TemporaryDirectory
import json
import os
import shutil
import subprocess
import sys
import tarfile

from steampipe import APP, PACKAGE, EXECUTABLES, LAUNCH, app_script, depot_script, digest, inventory


def permissions(member):
    # Preserve execute bits across artifact stores and restrictive build umasks.
    member.mode = 0o755 if member.isdir() or member.mode & 0o111 else 0o644
    member.uid = member.gid = 0
    member.uname = member.gname = ""
    return member


def stage(cmake, config, platform, version, edition, arch):
    if config != "Release":
        sys.exit("Steam depots require a Release build")
    build = Path.cwd()
    output = build / "steam"
    output.mkdir(exist_ok=True)
    kit = f"{PACKAGE}-{version}-{edition}-SteamPipe"
    archive = output / f"{kit}-{platform}-{arch}.tar.gz"
    with TemporaryDirectory(dir=output) as temp:
        root = Path(temp) / kit
        content = root / "content" / platform
        command = [cmake, "--install", str(build), "--component", "Runtime",
                   "--config", config, "--prefix", str(content)]
        if platform == "linux":
            command.append("--strip")
        env = os.environ.copy()
        env.pop("DESTDIR", None)
        subprocess.run(command, env=env, check=True)
        executable = content / EXECUTABLES[platform]
        # Sign the final installed copy before checksums and distribution.
        signer = os.environ.get("ENGINE_STEAM_SIGNER")
        if signer and platform in ("windows", "macos"):
            subprocess.run([signer, content / LAUNCH[platform]], check=True)
        if platform == "macos":
            subprocess.run(["codesign", "--verify", "--deep", "--strict", content / f"{APP}.app"], check=True)
        subprocess.run([executable, "--check-install"], cwd=temp, check=True)
        manifest = dict(version=version, edition=edition, platform=platform, architecture=arch,
                        files=inventory(content, platform))
        for folder in ("manifests", "templates"):
            (root / folder).mkdir()
        (root / "manifests" / f"{platform}.json").write_text(
            json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8")
        # Templates are illustrative. The included helper renders a combined build.
        ids = {platform: f"@{platform.upper()}_DEPOT_ID@"}
        (root / "templates" / f"app_{platform}.vdf.in").write_text(
            app_script((version, edition), "@APP_ID@", ids, True), encoding="utf-8")
        (root / "templates" / f"depot_{platform}.vdf.in").write_text(
            depot_script(platform, ids[platform]), encoding="utf-8")
        source = Path(__file__).resolve().parent
        shutil.copyfile(source / "steampipe.py", root / "steampipe.py")
        shutil.copyfile(source.parents[1] / "docs/steam.md", root / "README.md")
        pending = Path(temp) / archive.name
        with tarfile.open(pending, "w:gz", compresslevel=6) as tar:
            tar.add(root, arcname=kit, filter=permissions)
        pending.replace(archive)
        Path(str(archive) + ".sha256").write_text(f"{digest(archive)}  {archive.name}\n", encoding="ascii")
        print(f"SteamPipe kit: {archive}")


if __name__ == "__main__":
    stage(*sys.argv[1:])
