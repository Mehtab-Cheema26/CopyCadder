"""Preview text geometry with Matplotlib, without importing robot packages."""

import argparse
from pathlib import Path
import textwrap


def draw_preview(layout, axes, *, show_travel=True):
    """Draw separate pen-down contours and optional projected pen-up moves."""
    from matplotlib.lines import Line2D

    if show_travel:
        for start, end in layout.pen_up_moves:
            axes.plot(
                (start[0], end[0]), (start[1], end[1]),
                color="#94a3b8", linestyle="--", linewidth=0.7, alpha=0.7,
            )
    for stroke in layout.strokes:
        xs, ys = zip(*stroke.points)
        axes.plot(xs, ys, color="#0f766e", linewidth=1.4)
    starts = [stroke.points[0] for stroke in layout.strokes]
    axes.scatter(*zip(*starts), color="#f97316", s=12, zorder=3)
    handles = [Line2D([0], [0], color="#0f766e", label="Pen down: font outlines")]
    if show_travel:
        handles.append(Line2D(
            [0], [0], color="#94a3b8", linestyle="--", label="Pen-up travel: 2D projection"
        ))
    handles.append(Line2D(
        [0], [0], marker="o", linestyle="none", color="#f97316", label="Contour starts"
    ))
    axes.legend(handles=handles, loc="upper center", bbox_to_anchor=(0.5, -0.18),
                ncol=1, frameon=False, fontsize=9)
    axes.set_aspect("equal", adjustable="datalim")
    axes.invert_yaxis()
    axes.margins(0.08)
    axes.grid(True, color="#e2e8f0", linewidth=0.6)
    axes.set_xlabel("X (mm)")
    axes.set_ylabel("Y (mm, increasing downward)")
    axes.set_title(textwrap.shorten(repr(layout.text), width=90), fontsize=11, pad=12)


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Preview letter outlines and pen-up travel without a robot or robot drivers."
    )
    parser.add_argument("text", nargs="?", default="CopyCadder", help="Text to preview (default: CopyCadder).")
    parser.add_argument("--font", type=Path, help="Optional .ttf/.otf file; defaults to Matplotlib's bundled DejaVu Sans.")
    parser.add_argument("--height-mm", type=float, default=30.0, help="Uppercase letter height in mm (default: 30).")
    parser.add_argument("--letter-gap-mm", type=float, default=3.0, help="Extra gap between letters in mm (default: 3).")
    parser.add_argument("--line-gap-mm", type=float, default=12.0, help="Extra baseline gap beyond letter height (default: 12).")
    parser.add_argument("--hide-travel", action="store_true", help="Hide dashed pen-up connections.")
    parser.add_argument("--output", type=Path, help="Save .png, .svg, or .pdf instead of opening a window.")
    args = parser.parse_args(argv)
    if args.output and args.output.suffix.lower() not in {".png", ".svg", ".pdf"}:
        parser.error("--output must end in .png, .svg, or .pdf.")

    try:
        from text_geometry import layout_text
    except ImportError:
        parser.exit(2, "Install the preview dependencies: python -m pip install -r requirements-preview.txt\n")
    try:
        layout = layout_text(
            args.text, font_path=args.font, height_mm=args.height_mm,
            letter_gap_mm=args.letter_gap_mm, line_gap_mm=args.line_gap_mm,
        )
    except ValueError as error:
        parser.error(str(error))

    if args.output:
        from matplotlib.backends.backend_agg import FigureCanvasAgg
        from matplotlib.figure import Figure

        figure = Figure(figsize=(11, 4.5))
        FigureCanvasAgg(figure)
        axes = figure.subplots()
    else:
        try:
            import matplotlib.pyplot as plt

            figure, axes = plt.subplots(figsize=(11, 4.5))
        except (ImportError, RuntimeError):
            parser.error("Interactive plotting is unavailable; save an image with --output preview.png.")
        if figure.canvas.required_interactive_framework is None:
            plt.close(figure)
            parser.error("No desktop plotting backend is available; use --output preview.png.")
    draw_preview(layout, axes, show_travel=not args.hide_travel)
    figure.suptitle("CopyCadder | standalone 2D preview", fontsize=17, fontweight="bold")
    figure.tight_layout(rect=(0, 0.07, 1, 0.92))
    print(f"Font: {layout.font_path.name}")
    print(f"Contours: {len(layout.strokes)} | Pen-up moves: {len(layout.pen_up_moves)}")
    if args.output:
        try:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            figure.savefig(args.output, dpi=160, bbox_inches="tight", facecolor="white")
        except OSError as error:
            parser.error(f"Cannot save preview: {error}")
        print(f"Saved preview to {args.output}")
    else:
        plt.show()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
