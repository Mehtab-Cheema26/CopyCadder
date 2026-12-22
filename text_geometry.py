"""Font-outline geometry for the standalone preview; no robot dependencies."""

from dataclasses import dataclass
from math import isfinite
from pathlib import Path

from matplotlib import get_data_path
from matplotlib.font_manager import FontProperties
from matplotlib.ft2font import FT2Font
from matplotlib.textpath import TextPath, TextToPath

Point = tuple[float, float]


@dataclass(frozen=True)
class Stroke:
    character: str
    character_index: int
    points: tuple[Point, ...]


@dataclass(frozen=True)
class TextLayout:
    text: str
    font_path: Path
    strokes: tuple[Stroke, ...]

    @property
    def pen_up_moves(self) -> tuple[tuple[Point, Point], ...]:
        """Straight 2D travel between contours, with the pen conceptually raised."""
        return tuple(
            (previous.points[-1], following.points[0])
            for previous, following in zip(self.strokes, self.strokes[1:])
            if previous.points[-1] != following.points[0]
        )

    @property
    def bounds(self) -> tuple[float, float, float, float]:
        points = [point for stroke in self.strokes for point in stroke.points]
        xs, ys = zip(*points)
        return min(xs), min(ys), max(xs), max(ys)


def layout_text(
    text: str,
    *,
    font_path: str | Path | None = None,
    height_mm: float = 30.0,
    letter_gap_mm: float = 3.0,
    line_gap_mm: float = 12.0,
) -> TextLayout:
    """Lay out font contours in millimeters, with tool-style Y increasing down.

    Spaces advance horizontally and newlines start a new line. Curved contours
    are flattened to polylines by Matplotlib, including their closing segments.
    The uppercase H height establishes the requested scale for ordinary fonts.
    This is display geometry, not an executable or calibrated robot trajectory.
    """
    if not isinstance(text, str) or not text.strip():
        raise ValueError("Enter at least one drawable character.")
    for name, value, allow_zero in (
        ("height_mm", height_mm, False),
        ("letter_gap_mm", letter_gap_mm, True),
        ("line_gap_mm", line_gap_mm, True),
    ):
        if not isfinite(value) or value < 0 or (value == 0 and not allow_zero):
            qualifier = "non-negative" if allow_zero else "positive"
            raise ValueError(f"{name} must be finite and {qualifier}.")

    font_file = (
        Path(font_path).expanduser()
        if font_path is not None
        else Path(get_data_path()) / "fonts" / "ttf" / "DejaVuSans.ttf"
    )
    if not font_file.is_file():
        raise ValueError(f"Font file not found: {font_file}")
    try:
        face = FT2Font(str(font_file))
    except (OSError, RuntimeError) as error:
        raise ValueError(f"Cannot read font file: {font_file}") from error

    normalized = text.replace("\r\n", "\n").replace("\r", "\n").expandtabs(4)
    missing = sorted(
        {character for character in normalized if not character.isspace()
         and face.get_char_index(ord(character)) == 0}
    )
    if missing:
        codes = ", ".join(f"U+{ord(character):04X}" for character in missing)
        raise ValueError(f"The selected font has no glyph for {codes}; use another --font.")

    # Flatten at a large font size so the curve approximation retains detail.
    font_size = 1000.0
    font = FontProperties(fname=str(font_file), size=font_size)
    if face.get_char_index(ord("H")):
        reference_height = TextPath((0, 0), "H", size=font_size, prop=font).get_extents().height
    else:
        reference_height = face.ascender / face.units_per_EM * font_size
    if not isfinite(reference_height) or reference_height <= 0:
        raise ValueError("The selected font does not provide usable height metrics.")
    scale = height_mm / reference_height
    metrics = TextToPath()
    x, baseline = 0.0, 0.0
    strokes = []
    for index, character in enumerate(normalized):
        if character == "\n":
            x = 0.0
            baseline += height_mm + line_gap_mm
            continue
        glyph = " " if character.isspace() else character
        advance = metrics.get_text_width_height_descent(glyph, font, ismath=False)[0] * scale
        if not character.isspace():
            path = TextPath((0, 0), character, size=font_size, prop=font)
            for contour in path.to_polygons(closed_only=False):
                if len(contour) >= 2:
                    points = tuple(
                        (float(x + px * scale), float(baseline - py * scale))
                        for px, py in contour
                    )
                    strokes.append(Stroke(character, index, points))
            x += letter_gap_mm
        x += advance

    if not strokes:
        raise ValueError("The selected text does not contain any drawable font contours.")
    return TextLayout(normalized, font_file, tuple(strokes))
