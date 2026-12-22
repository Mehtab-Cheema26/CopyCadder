import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from text_geometry import layout_text

ROOT = Path(__file__).resolve().parents[1]


class GeometryTests(unittest.TestCase):
    def test_empty_or_whitespace_input_has_clear_error(self):
        for text in ("", " ", "\t\n"):
            with self.subTest(text=text), self.assertRaisesRegex(ValueError, "drawable"):
                layout_text(text)

    def test_curved_glyph_retains_detail_and_closed_contours(self):
        layout = layout_text("O")
        self.assertEqual(len(layout.strokes), 2)
        for stroke in layout.strokes:
            self.assertGreater(len(stroke.points), 20)
            self.assertEqual(stroke.points[0], stroke.points[-1])
            self.assertTrue(all(math.isfinite(v) for point in stroke.points for v in point))

    def test_requested_height_and_scaling(self):
        small, large = layout_text("H", height_mm=10), layout_text("H", height_mm=20)
        self.assertAlmostEqual(small.bounds[3] - small.bounds[1], 10)
        for original, scaled in zip(small.strokes[0].points, large.strokes[0].points):
            self.assertAlmostEqual(scaled[0], original[0] * 2)
            self.assertAlmostEqual(scaled[1], original[1] * 2)

    def test_leading_and_word_spaces_produce_real_gaps(self):
        normal, leading = layout_text("H"), layout_text("  H")
        self.assertGreater(leading.bounds[0], normal.bounds[0])
        tight, spaced = layout_text("HH"), layout_text("H H")
        self.assertGreater(spaced.bounds[2], tight.bounds[2])

    def test_newline_resets_x_and_advances_downward(self):
        layout = layout_text("H\nH", height_mm=30, line_gap_mm=12)
        first = next(stroke for stroke in layout.strokes if stroke.character_index == 0)
        second = next(stroke for stroke in layout.strokes if stroke.character_index == 2)
        self.assertAlmostEqual(first.points[0][0], second.points[0][0])
        self.assertAlmostEqual(second.points[0][1] - first.points[0][1], 42)

    def test_pen_up_travel_does_not_merge_glyph_contours(self):
        layout = layout_text("O O")
        self.assertEqual(len(layout.strokes), 4)
        self.assertEqual(len(layout.pen_up_moves), 3)
        for previous, following, travel in zip(layout.strokes, layout.strokes[1:], layout.pen_up_moves):
            self.assertEqual(travel, (previous.points[-1], following.points[0]))

    def test_invalid_geometry_settings_are_rejected(self):
        for kwargs in ({"height_mm": 0}, {"height_mm": float("nan")},
                       {"letter_gap_mm": -1}, {"line_gap_mm": float("inf")}):
            with self.subTest(kwargs=kwargs), self.assertRaisesRegex(ValueError, "finite"):
                layout_text("H", **kwargs)

    def test_missing_font_and_unsupported_character_are_explained(self):
        with tempfile.TemporaryDirectory() as directory:
            with self.assertRaisesRegex(ValueError, "Font file not found"):
                layout_text("H", font_path=Path(directory) / "missing.ttf")
        with self.assertRaisesRegex(ValueError, "U\\+10FFFF"):
            layout_text("\U0010ffff")


class CommandLineTests(unittest.TestCase):
    def run_preview(self, *arguments, env_overrides=None):
        env = os.environ.copy()
        env.pop("COPYCADDER_MOTION_PACKAGE", None)
        env.pop("COPYCADDER_CONTROLLER_PACKAGE", None)
        env.update(env_overrides or {})
        return subprocess.run(
            [sys.executable, str(ROOT / "preview_text.py"), *arguments],
            cwd=ROOT, env=env, capture_output=True, text=True, timeout=30,
        )

    def test_headless_png_works_without_robot_packages_or_custom_font(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "nested" / "hello.png"
            result = self.run_preview("  Hello world", "--output", str(output))
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual(output.read_bytes()[:8], b"\x89PNG\r\n\x1a\n")
            self.assertIn("DejaVuSans.ttf", result.stdout)

    def test_empty_input_is_a_usage_error_not_a_traceback(self):
        result = self.run_preview("", "--output", "unused.png")
        self.assertEqual(result.returncode, 2)
        self.assertIn("drawable", result.stderr)
        self.assertNotIn("Traceback", result.stderr)

    def test_help_is_available_without_robot_configuration(self):
        result = self.run_preview("--help")
        self.assertEqual(result.returncode, 0)
        self.assertIn("--output", result.stdout)

    def test_headless_desktop_request_explains_how_to_save(self):
        result = self.run_preview("Hello", env_overrides={"MPLBACKEND": "Agg"})
        self.assertEqual(result.returncode, 2)
        self.assertIn("--output preview.png", result.stderr)
        self.assertNotIn("Traceback", result.stderr)

    def test_svg_export_and_custom_font_work_without_robot_configuration(self):
        font = layout_text("H").font_path
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "hello.svg"
            result = self.run_preview("O", "--font", str(font), "--hide-travel", "--output", str(output))
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn("<svg", output.read_text(encoding="utf-8"))


if __name__ == "__main__":
    unittest.main()
