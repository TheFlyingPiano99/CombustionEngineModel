from contextlib import redirect_stderr
from io import StringIO
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools/steam"))
import steampipe


class SteamScripts(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        (self.root / "manifests").mkdir()
        self.args = ["--app-id", "100"]
        for index, (platform, binary) in enumerate(steampipe.EXECUTABLES.items()):
            self.args.extend(["--" + platform, str(101 + index)])
            folder = self.root / "content" / platform
            exe = folder / binary
            exe.parent.mkdir(parents=True)
            exe.write_bytes(b"fixture")
            exe.chmod(0o755)
            manifest = dict(platform=platform, version="1.2.3", edition="workshop",
                            files=steampipe.inventory(folder, platform))
            (self.root / "manifests" / f"{platform}.json").write_text(json.dumps(manifest))

    def test_preview_and_upload(self):
        for preview, folder in [(True, "preview"), (False, "upload")]:
            steampipe.prepare(self.root, self.args + ([] if preview else ["--with-upload"]))
            scripts = self.root / folder
            app = (scripts / "app_build.vdf").read_text()
            self.assertIn(f'"Preview" "{int(preview)}"', app)
            self.assertNotIn("SetLive", app)
            if preview:
                self.assertFalse((self.root / "upload").exists())
            for index, platform in enumerate(steampipe.EXECUTABLES):
                self.assertIn(f'"{101 + index}" "depot_{platform}.vdf"', app)
                depot = (scripts / f"depot_{platform}.vdf").read_text()
                self.assertIn(f'"DepotID" "{101 + index}"', depot)
                self.assertIn(f'"ContentRoot" "../content/{platform}"', depot)
                self.assertIn('"FileExclusion" "steam_appid.txt"', depot)

    def test_invalid_or_missing_ids(self):
        for args in [self.args[:-2], self.args[:-1] + ["101"], self.args[:-1] + ["0"],
                     self.args[:-1] + ['1"'], self.args[:-1] + ["4294967296"]]:
            with self.assertRaises(SystemExit), redirect_stderr(StringIO()):
                steampipe.prepare(self.root, args)
        self.assertFalse((self.root / "preview").exists())

    def test_stale_content(self):
        folder = self.root / "content/linux"
        for name in ("extra.txt", "steam_appid.txt", "session.cfg"):
            (folder / name).write_text("extra")
            with self.assertRaises(ValueError):
                steampipe.verify(self.root)
            (folder / name).unlink()
        (folder / steampipe.EXECUTABLES["linux"]).write_bytes(b"replaced")
        with self.assertRaises(ValueError):
            steampipe.verify(self.root)

    @unittest.skipIf(os.name == "nt", "POSIX permissions and symlinks")
    def test_unsafe_layout(self):
        folder = self.root / "content/linux"
        exe = folder / steampipe.EXECUTABLES["linux"]
        exe.chmod(0o644)
        with self.assertRaisesRegex(ValueError, "executable permission"):
            steampipe.inventory(folder, "linux")
        exe.chmod(0o755)
        link = folder / "alias"
        link.symlink_to(exe)
        with self.assertRaisesRegex(ValueError, "Symlink"):
            steampipe.inventory(folder, "linux")
        link.unlink()
        if not (folder / "BIN").exists():
            (folder / "BIN").mkdir()
            with self.assertRaisesRegex(ValueError, "case collision"):
                steampipe.inventory(folder, "linux")

    def test_deprecated_dashboard(self):
        for file in (self.root / "manifests").glob("*.json"):
            file.write_text(file.read_text().replace("workshop", "dashboard"))
        with self.assertRaises(ValueError):
            steampipe.verify(self.root)


if __name__ == "__main__":
    unittest.main()
