import json
from pathlib import Path
import sqlite3
import tempfile
import unittest
from unittest.mock import patch

from tools.import_player_data import destination, migrate


class PlayerDataTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.source = self.root / "Old profile"
        self.source.mkdir()

    def test_macos_folders(self):
        with patch("sys.platform", "darwin"):
            home = {"HOME": self.root}
            self.assertEqual(destination("Bible", home, False), self.root / "Library/Application Support/Passing Through/Bible")
            self.assertEqual(destination("Cache", home, False), self.root / "Library/Caches/Passing Through")

    @patch("sys.platform", "linux")
    def test_platform_folders(self):
        game = self.root / "Passing Through"
        for kind in ("Bible", "Cache"):
            self.assertEqual(destination(kind, {"LOCALAPPDATA": self.root}, True), game / kind)
        xdg = {"XDG_DATA_HOME": self.root, "XDG_CACHE_HOME": self.root}
        self.assertEqual(destination("Bible", xdg, False), game / "Bible")
        self.assertEqual(destination("Cache", xdg, False), game)
        home = {"HOME": self.root}
        self.assertEqual(destination("Bible", home, False), self.root / ".local/share/Passing Through/Bible")
        self.assertEqual(destination("Cache", home, False), self.root / ".cache/Passing Through")

    def test_interrupted_and_repeated_import(self):
        target = self.root / "Passing Through/Bible"
        (self.source / "bookmarks.json").write_text('{"verse": 12}')
        (self.source / "KJV.csv").write_text("Genesis,1,1,Text")
        with patch("shutil.copyfile", side_effect=OSError("interrupted")):
            with self.assertRaises(OSError):
                migrate(self.source, target, "Bible")
        self.assertEqual(list(target.parent.iterdir()), [])
        migrate(self.source, target, "Bible")
        self.assertEqual(json.loads((target / "bookmarks.json").read_text()), {"verse": 12})
        self.assertEqual((target / "KJV.csv").read_text(), "Genesis,1,1,Text")
        (target / "bookmarks.json").write_text("new")
        migrate(self.source, target, "Bible")
        self.assertEqual((target / "bookmarks.json").read_text(), "new")
        self.assertEqual((self.source / "bookmarks.json").read_text(), '{"verse": 12}')

    def test_offline_cache(self):
        target = self.root / "Passing Through/Cache"
        name = "terrain-v1.sqlite"
        db = sqlite3.connect(self.source / name)
        self.addCleanup(db.close)
        db.execute("PRAGMA journal_mode=WAL")
        db.execute("CREATE TABLE tiles AS SELECT 42 AS id")
        db.commit()
        migrate(self.source, target, "Cache")
        self.assertTrue((target / (name + "-wal")).exists())
        copy = sqlite3.connect(target / name)
        self.addCleanup(copy.close)
        self.assertEqual(copy.execute("SELECT id FROM tiles").fetchone(), (42,))


if __name__ == "__main__":
    unittest.main()
