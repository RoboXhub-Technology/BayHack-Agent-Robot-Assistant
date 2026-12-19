"""Use in-memory fixture measurements only. No robot, camera or ROS."""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
from xml.etree import ElementTree

from bayhack.wave_result import save_wave_result


def pose(j6):
    return [0., .02, .03, -.08, 0., j6, -.001]


class WaveResultTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name) / "runs"
        self.wave = dict(mode="executed", verified=True, wave=True, skill="wrist_demo", channel="can2",
                         start_rad=pose(.01), end_rad=pose(.13), final_rad=pose(.126),
                         j6_trace=[[i*200, .011+i*.005] for i in range(23)] + [[4521, .126]])

    def test_self_contained_curve_uses_measured_start_and_elapsed_time(self):
        path = save_wave_result(self.wave, self.folder)
        self.assertEqual(path.suffix, ".svg")
        svg = ElementTree.parse(path).getroot()
        labels = "".join(svg.itertext())
        for value in ("+6.59°", "+6.82°", "-0.23°", "4.521 s", "含复检"):
            self.assertIn(value, labels)
        self.assertEqual(len(svg.find("{*}polyline").get("points").split()), 24)
        self.assertNotRegex(path.read_text(encoding="utf-8"), r"script|href=|<image|延迟")

    def test_graph_does_not_span_missing_observations(self):
        self.wave["j6_trace"] = [[0, .011], [250, .02], [501, .03], [740, .04], [4521, .126]]
        svg = ElementTree.parse(save_wave_result(self.wave, self.folder)).getroot()
        self.assertEqual([len(p.get("points").split()) for p in svg.findall("{*}polyline")], [2, 2])
        self.assertIn("反馈间隔已断开", "".join(svg.itertext()))

    def test_negative_wrist_goal(self):
        self.wave.update(start_rad=pose(3.), end_rad=pose(2.88), final_rad=pose(2.88),
                         j6_trace=[[0, 3.], [2010, 2.95], [4601, 2.88]])
        self.assertIn("-6.88°", save_wave_result(self.wave, self.folder).read_text(encoding="utf-8"))

    def test_no_card_for_simulation_missing_feedback_or_unverified_result(self):
        for changes in (dict(mode="preview"), dict(synthetic=True), dict(simulated=True),
                        dict(verified=1), dict(wave=False), dict(channel="can0"), dict(skill="other"),
                        dict(final_rad=pose(.03)), dict(final_rad=[.5, *pose(.126)[1:]]),
                        dict(end_rad=pose(.135)), dict(start_rad=[0.]*6), dict(end_rad=pose(float("inf"))),
                        dict(j6_trace=None), dict(j6_trace=[[0, .011]]), dict(j6_trace=[[0, .011], [0, .126]]),
                        dict(j6_trace=[[1, .011], [4000, .126]]), dict(j6_trace=[[0, .2], [4000, .126]]),
                        dict(j6_trace=[[0, .011], [4000, .125]]), dict(j6_trace=[[0, .011], [4000., .126]]),
                        dict(j6_trace=[[0, .011], [100, float("nan")], [4000, .126]])):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                save_wave_result({**self.wave, **changes}, self.folder)
        self.assertFalse(self.folder.exists())

    def test_existing_file_survives_timestamp_collision(self):
        with patch("bayhack.wave_result.datetime") as clock:
            clock.now.return_value.strftime.return_value = "wave-fixed.svg"
            previous = save_wave_result(self.wave, self.folder)
            before = previous.read_bytes()
            with self.assertRaises(FileExistsError):
                save_wave_result(self.wave, self.folder)
            self.assertEqual(previous.read_bytes(), before)
