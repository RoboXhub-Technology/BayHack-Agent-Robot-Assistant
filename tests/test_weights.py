from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from bayhack.weights import DEFAULT, PROFILES, ensure, main


class WeightTests(unittest.TestCase):
    def setUp(self):
        self.temp = TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.path = Path(self.temp.name)
        self.model = {"file": "test.gguf", "sha256": sha256(b"good").hexdigest(), "bytes": 4}
        self.repo = {"repo": "Qwen/test", "revision": "a" * 40}

    def test_pairs(self):
        self.assertEqual(len(PROFILES), 5)
        for key, (repo, llm, vision) in PROFILES.items():
            with self.subTest(key=key):
                self.assertRegex(repo["revision"], "^[a-f0-9]{40}$")
                for f in (llm, vision):
                    self.assertRegex(f["sha256"], "^[a-f0-9]{64}$")
                    self.assertIn(key.rsplit("-", 1)[0].upper() + "-Instruct", f["file"])
                self.assertTrue(vision["file"].startswith("mmproj-"))

    def test_existing_corruption_not_replaced(self):
        path = self.path / "test.gguf"
        for value in (b"bad!", b"x"):
            path.write_bytes(value)
            with self.assertRaises(ValueError):
                ensure(self.path, self.repo, self.model, True)
            self.assertEqual(path.read_bytes(), value)

    @patch("bayhack.weights.subprocess.run")
    def test_resume_and_reuse(self, run):
        partial = self.path / "test.gguf.part"
        partial.write_bytes(b"go")
        def fake_curl(argv, check):
            self.assertIn("--continue-at", argv)
            self.assertTrue(argv[-1].endswith("/" + self.repo["revision"] + "/test.gguf"))
            self.assertEqual(Path(argv[argv.index("--output") + 1]), partial)
            with partial.open("ab") as stream:
                stream.write(b"od")
        run.side_effect = fake_curl
        path = ensure(self.path, self.repo, self.model, True)
        self.assertFalse(partial.exists())
        self.assertEqual(path.read_bytes(), b"good")
        ensure(self.path, self.repo, self.model, True)
        run.assert_called_once()

    @patch("bayhack.weights.os.execv")
    @patch("bayhack.weights.check")
    def test_launch(self, check, execute):
        server = self.path / "llama-server"
        server.touch()
        with patch("sys.argv", ["weights", "serve", "--server", str(server)]):
            main()
        self.assertEqual(check.call_count, 2)
        argv = execute.call_args.args[1]
        self.assertEqual(argv[argv.index("--host") + 1], "127.0.0.1")
        self.assertEqual(Path(argv[argv.index("--mmproj") + 1]).name, PROFILES[DEFAULT][2]["file"])
