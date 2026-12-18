"""Persistence checks using only temporary files and synthetic event dictionaries."""
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from bayhack.desk_log import DeskLog, MAX_EVENTS


OPTIONS = dict(count=1, lift_mm=100., tolerance_mm=10.)


class DeskLogTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name).resolve()
        self.path = self.root / "session.json"

    def read(self):
        return json.loads(self.path.read_text(encoding="utf-8"))

    def test_explicit_session_is_distinct_from_handeye_and_saved_after_each_event(self):
        events = [
            {"kind": "table", "intrinsics": {"fx": 648.1}, "plane": [0., 0., -1., 850.]},
            {"kind": "palm", "height_mm": 80.},
            {"kind": "rest", "height_mm": 35.},
            {"kind": "lift", "height_mm": 88.},
            {"kind": "done", "height_mm": 135.},
        ]
        with DeskLog(self.path, **OPTIONS) as log:
            self.assertEqual(log.path, self.path)
            data = self.read()
            self.assertEqual(data["schema"], "bayhack.desk-session.v1")
            self.assertEqual(data["coordinate_frame"], "camera_optical")
            self.assertEqual(data["height_reference"], "fitted_table_plane")
            self.assertEqual(data["height_unit"], "mm")
            self.assertEqual(data["settings"], OPTIONS)
            self.assertEqual(data["events"], [])
            for flag in ("complete", "robot_motion", "handeye_calibration"):
                self.assertIs(data[flag], False)
            for i, event in enumerate(events, 1):
                log.record(event)
                data = self.read()
                self.assertEqual(data["events"], events[:i])
                self.assertIs(data["complete"], i == len(events))
            with self.assertRaises(ValueError):
                log.record({"kind": "lift"})
        self.assertEqual(self.read(), data)
        self.assertNotIn("validation_passed", data)
        self.assertNotIn("samples", data)

    def test_default_location_and_interrupt_keep_an_incomplete_snapshot(self):
        old = Path.cwd()
        try:
            os.chdir(self.root)
            with self.assertRaises(KeyboardInterrupt):
                with DeskLog(None, **OPTIONS) as log:
                    self.path = log.path
                    self.assertEqual(log.path.parent, self.root / "runs")
                    self.assertRegex(log.path.name, r"^desk-\d{8}T\d{6}-\d{6}Z\.json$")
                    log.record({"kind": "table"})
                    raise KeyboardInterrupt
        finally:
            os.chdir(old)
        self.assertEqual(self.read()["events"], [{"kind": "table"}])
        self.assertIs(self.read()["complete"], False)
        with self.assertRaises(RuntimeError):
            log.record({"kind": "done"})

    def test_rejects_bad_names_existing_files_and_duplicate_writers(self):
        with self.assertRaises(ValueError):
            with DeskLog(self.root / "session.txt", **OPTIONS):
                self.fail()
        with DeskLog(self.path, **OPTIONS):
            original = self.path.read_bytes()
            with self.assertRaises(FileExistsError):
                with DeskLog(self.path, **OPTIONS):
                    self.fail()
        self.assertEqual(self.path.read_bytes(), original)
        self.assertEqual(list(self.root.iterdir()), [self.path])

    def test_rejects_external_edits_and_replacements(self):
        with DeskLog(self.path, **OPTIONS) as log:
            original = self.path.read_bytes()
            edited = original.replace(b"table", b"TABLE")
            self.path.write_bytes(edited)
            with self.assertRaises(ValueError):
                log.record({"kind": "palm"})
            self.assertEqual(self.path.read_bytes(), edited)
            other = self.root / "other.json"
            other.write_bytes(original)
            other.replace(self.path)
            with self.assertRaises(ValueError):
                log.record({"kind": "palm"})
            self.assertEqual(self.path.read_bytes(), original)

    def test_rejects_links_without_touching_destination(self):
        target = self.root / "other.json"
        link = self.root / "link"
        destination = self.root / "destination"
        destination.mkdir()
        if os.name == "nt":
            # Windows symlinks require special privileges. Exercise a hard link
            # and directory junction on a regular non-administrator account.
            import _winapi
            try:
                _winapi.CreateJunction(str(destination), str(link))
                target.write_bytes(b"keep")
                os.link(target, self.path)
            except PermissionError:
                self.skipTest("Windows sandbox does not permit test links")
        else:
            self.path.symlink_to(target)
            link.symlink_to(destination, target_is_directory=True)
        with self.assertRaises((ValueError, OSError)):
            with DeskLog(self.path, **OPTIONS):
                self.fail()
        if os.name == "nt":
            self.assertEqual(target.read_bytes(), b"keep")
        else:
            self.assertFalse(target.exists())
        with self.assertRaises(ValueError):
            with DeskLog(link / "nested" / "session.json", **OPTIONS):
                self.fail()
        self.assertFalse((destination / "nested").exists())

    def test_refuses_new_hard_link_during_sampling(self):
        with DeskLog(self.path, **OPTIONS) as log:
            alias = self.root / "alias.json"
            try:
                os.link(self.path, alias)
            except PermissionError:
                self.skipTest("sandbox does not permit test hard links")
            with self.assertRaises(ValueError):
                log.record({"kind": "done"})
            self.assertTrue(alias.samefile(self.path))
            self.assertFalse(self.read()["complete"])

    def test_bad_values_and_failed_publish_do_not_corrupt_last_good_record(self):
        with DeskLog(self.path, **OPTIONS) as log:
            table = {"kind": "table", "plane": [1.]}
            log.record(table)
            original = self.path.read_bytes()
            table["plane"][0] = 9.
            for bad in (float("nan"), float("inf")):
                with self.assertRaises(ValueError):
                    log.record({"kind": "lift", "height_mm": bad})
            with patch("bayhack.desk_log.os.replace", side_effect=OSError("disk full")):
                with self.assertRaises(OSError):
                    log.record({"kind": "done"})
            self.assertEqual(self.path.read_bytes(), original)
            self.assertEqual(list(self.root.iterdir()), [self.path])
            log.record({"kind": "palm"})
        data = self.read()
        self.assertIs(data["complete"], False)
        self.assertEqual(data["events"], [{"kind": "table", "plane": [1.]}, {"kind": "palm"}])

    def test_event_limit_preserves_last_good_record(self):
        with patch("bayhack.desk_log.MAX_EVENTS", 2), DeskLog(self.path, **OPTIONS) as log:
            log.record({"kind": "table"})
            log.record({"kind": "palm"})
            with self.assertRaises(ValueError):
                log.record({"kind": "done"})
        self.assertEqual(MAX_EVENTS, 200)
        self.assertFalse(self.read()["complete"])
        self.assertEqual(len(self.read()["events"]), 2)
