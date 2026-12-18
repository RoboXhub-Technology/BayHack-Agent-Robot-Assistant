from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
import os
from pathlib import Path
import stat
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from bayhack import teach


class OfflineBoundaryTests(unittest.TestCase):
    def test_virtual_points_are_rejected_by_the_arm_site_parser(self):
        from bayhack import rs

        guide = (teach.PACKAGE.parent / "docs" / "teach.md").read_text(encoding="utf-8")
        virtual = guide.split("```json\n", 1)[1].split("```", 1)[0]
        for example in (True, False):
            with self.assertRaisesRegex(ValueError, "工位字段"):
                rs.parse_site(virtual, example=example)

    def test_real_page_bundles_the_offline_assets_and_disallows_connections(self):
        html = teach._render().decode("utf-8")
        self.assertIn("connect-src 'none'", html)
        self.assertIn("CERN Open Hardware Licence Version 2", html)
        self.assertNotIn("<script src=", html)
        self.assertEqual(html.count("</script>"), len(teach.SCRIPTS))
        for entry in ("RSKinematics", "RSMesh", "RSPoses", "RSScene"):
            self.assertIn("globalThis." + entry, html)


class TeachTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name).resolve() / "offline test"
        self.package = self.root / "bayhack"
        self.assets = self.package / "teach_ui"
        self.assets.mkdir(parents=True)
        self.output = self.root / "runs" / "b601-teach.html"
        self.template = self.assets / "index.html"
        self.template.write_text("<!doctype html><head><!--STYLE--></head><body><!--SCRIPTS--></body>")
        self.style = self.assets / "style.css"
        self.style.write_text("body { color: red }")
        for name in ("app", "poses", "scene", "kinematics", "mesh"):
            (self.assets / f"{name}.js").write_text(f"// {name}")
        local = patch.object(teach, "PACKAGE", self.package)
        local.start()
        self.addCleanup(local.stop)
        browser = patch.object(teach.webbrowser, "open", return_value=True)
        self.browser = browser.start()
        self.addCleanup(browser.stop)

    def run_cli(self, *args):
        with redirect_stdout(StringIO()) as out, redirect_stderr(StringIO()) as err:
            code = teach.main(args)
        return code, out.getvalue().strip(), err.getvalue()

    def test_builds_in_dependency_order_and_opens_local_uri_only(self):
        with patch("socket.socket.bind", side_effect=AssertionError), \
                patch("socket.socket.connect", side_effect=AssertionError):
            self.assertEqual(self.run_cli(), (0, str(self.output), ""))
        self.browser.assert_called_once_with(self.output.as_uri())
        html = self.output.read_text(encoding="utf-8")
        self.assertTrue(html.startswith("<!doctype html>"))
        self.assertIn("<style>\nbody { color: red }\n</style>", html)
        ordered = ("kinematics", "mesh", "poses", "scene", "app")
        self.assertIn("\n".join(f"<script>\n// {name}\n</script>" for name in ordered), html)
        self.assertNotIn("<!--STYLE-->", html)
        self.assertNotIn("<!--SCRIPTS-->", html)

    def test_standalone_module_needs_no_ros_hardware_or_third_party_packages(self):
        # Run the actual -m entry point with only teach.py and fake local assets.
        (self.package / "__init__.py").write_text("")
        (self.package / "teach.py").write_bytes(Path(teach.__file__).read_bytes())
        result = subprocess.run([sys.executable, "-B", "-S", "-m", "bayhack.teach", "--no-open"],
                                cwd=self.root, env={**os.environ, "PYTHONPATH": "", "PYTHONIOENCODING": "utf-8"},
                                capture_output=True, timeout=15, encoding="utf-8", check=True)
        self.assertEqual(result.stdout.strip(), str(self.output))
        self.assertEqual(list(self.output.parent.iterdir()), [self.output])

    def test_repeat_and_refresh_unedited_page_without_opening_browser(self):
        self.assertEqual(self.run_cli("--no-open"), (0, str(self.output), ""))
        original = self.output.read_bytes()
        self.assertEqual(teach.build().read_bytes(), original)
        self.style.write_text("body { color: green }")
        self.assertIn(b"green", teach.build().read_bytes())
        self.browser.assert_not_called()

    def test_refuses_unrelated_or_edited_file_even_with_generated_footer(self):
        page = teach.build().read_bytes()
        for contents in (b"", b"my file", page.replace(b"red", b"blue"), page + b"notes"):
            with self.subTest(contents=contents[:16]):
                self.output.write_bytes(contents)
                self.assertEqual(self.run_cli()[0], 1)
                self.assertEqual(self.output.read_bytes(), contents)
        self.browser.assert_not_called()

    def test_bad_or_missing_assets_preserve_previous_page(self):
        original = teach.build().read_bytes()
        self.template.write_text("<!--STYLE--><!--STYLE--><!--SCRIPTS-->")
        self.assertEqual(self.run_cli()[0], 1)
        self.template.write_text("<!--STYLE--><!--SCRIPTS-->")
        (self.assets / "mesh.js").unlink()
        self.assertEqual(self.run_cli()[0], 1)
        self.assertEqual(self.output.read_bytes(), original)
        self.browser.assert_not_called()

    def test_rejects_unsolicited_paths_actions_and_abbreviations(self):
        for args in (("--out", str(self.template)), ("--channel", "can2"), ("--execute",), ("--no",)):
            with self.subTest(args=args), self.assertRaises(SystemExit) as error:
                self.run_cli(*args)
            self.assertEqual(error.exception.code, 2)
        self.assertFalse(self.output.exists())
        self.browser.assert_not_called()

    def test_refuses_linked_files_and_directories_before_refresh(self):
        # Windows developer mode is not needed to exercise reparse and link checks.
        original = teach.build().read_bytes()
        self.style.write_text("body {}")
        lstat = Path.lstat
        for path, mode, links, attrs in (
            (self.output, stat.S_IFREG, 2, 0),
            (self.output, stat.S_IFLNK, 1, 0),
            (self.style, stat.S_IFLNK, 1, 0),
            (self.assets, stat.S_IFLNK, 1, 0),
            (self.output.parent, stat.S_IFDIR, 1, stat.FILE_ATTRIBUTE_REPARSE_POINT),
        ):
            def metadata(item):
                if item == path:
                    return SimpleNamespace(st_mode=mode, st_nlink=links, st_file_attributes=attrs)
                return lstat(item)

            with self.subTest(path=path, mode=mode), patch.object(Path, "lstat", metadata):
                self.assertEqual(self.run_cli()[0], 1)
                self.assertEqual(self.output.read_bytes(), original)
        self.browser.assert_not_called()

    def test_missing_browser_does_not_discard_page(self):
        self.browser.return_value = False
        code, path, notice = self.run_cli()
        self.assertEqual((code, path), (0, str(self.output)))
        self.assertTrue(notice)
        self.assertTrue(self.output.is_file())
