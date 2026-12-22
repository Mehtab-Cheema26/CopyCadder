# CopyCadder

**The Literate Robot — turning typed text into physical handwriting.**

CopyCadder is a robotics project that converts text into writing with a Franka robot, on both traditional paper and digital drawing tablets. It connects Python control, robot kinematics, and trajectory generation to take letters from a text prompt to a moving pen.

**Try it locally:** [Run the standalone 2D preview](#standalone-2d-preview) with standard Python and Matplotlib, without the robot environment.

[![Franka robot writing letters on paper](assets/copycadder-demo.gif)](https://www.youtube.com/shorts/B7mohUzTktA?feature=share)

*Short preview at 1.5× playback speed.*

**[Watch the full demo and use cases →](https://www.youtube.com/shorts/B7mohUzTktA?feature=share)**

<details>
<summary>Paper-writing close-up</summary>

![Close-up of the Franka robot writing on paper](assets/paper-writing-closeup.jpg)

A frame from the physical paper-writing demonstration.

</details>

## The project

Our team built the pipeline from text input to robot motion. One of the hardest challenges was producing clean, readable letters while working with real surface friction, pen contact, and spacing constraints. A letter path that looks right on screen still has to work when a physical tool touches a surface.

This was my first experience working with a real robot. Seeing code drive hardware in real time made the connection between kinematics, motion planning, and physical behavior tangible.

## How it works

```mermaid
flowchart LR
    A[Text input] --> B[Font outlines]
    B --> C[2D letter strokes]
    C --> D[3D poses and pen lifts]
    D --> E[Cartesian trajectory]
    E --> F[Joint trajectory]
    F --> G[Robot writing]
```

1. **Extract letter geometry.** Matplotlib's `TextPath` reads glyph outlines from the `ByteBounce.ttf` font and extracts straight-line strokes.
2. **Position the strokes.** The code scales and flips the coordinates, normalizes each letter's starting point, and applies letter and line offsets.
3. **Add pen lifts.** The 2D points become `SE3` poses, with lift, travel, and lower moves between strokes and letters.
4. **Generate motion.** A `RuckigMotionGenerator` produces Cartesian trajectories using relative velocity, acceleration, and jerk factors.
5. **Convert and execute.** The Cartesian path is converted to a joint trajectory using the Panda robot model, then sent to the simulator or physical controller after an execution prompt.

The standalone 2D preview separates font geometry from robot execution. The original robot scripts also include callbacks that report execution progress.

## Technology

| Component | Role |
| --- | --- |
| Python and NumPy | Geometry processing and trajectory assembly |
| Matplotlib | Font outline extraction and stroke visualization |
| Robotics Toolbox for Python | Panda robot model and kinematics |
| SpatialMath | `SE3` poses and coordinate transformations |
| Franka motion and simulation tools | Motion generation and simulation visualization |
| Franka robot controller bindings | Physical robot communication and trajectory execution |

## Repository contents

| File | Description |
| --- | --- |
| [`preview_text.py`](preview_text.py) | Standalone 2D preview with image export; run this first to explore the project without a robot. |
| [`text_geometry.py`](text_geometry.py) | Font-outline extraction, letter placement, and projected pen-up travel, with no robot imports. |
| [`requirements-preview.txt`](requirements-preview.txt) | Pinned Matplotlib dependency for the standalone preview. |
| [`tests/test_preview.py`](tests/test_preview.py) | Geometry and command-line tests that run without the robot environment. |
| [`write_text.py`](write_text.py) | Annotated implementation of the text-to-writing pipeline; the starting point for exploring the code. |
| [`trajectory_demo.py`](trajectory_demo.py) | Original implementation with detailed function documentation and trajectory progress reporting. |

## Setup and usage

### Standalone 2D preview

Use **Python 3.10 or newer**. From the repository directory, install the preview dependency and save an example:

```bash
python -m pip install -r requirements-preview.txt
python preview_text.py "Hello world" --output preview.png
```

Open `preview.png` to inspect the result. Image export works on headless machines and requires no Franka bindings, Robotics Toolbox, SpatialMath, motion package, robot configuration, or downloaded font. Matplotlib supplies the default DejaVu Sans font.

![Standalone font-outline preview of CopyCadder](assets/text-preview.png)

Teal lines are pen-down font contours, dashed gray lines show the 2D projection of pen-up travel between contours, and orange dots mark contour starts. Both axes use millimeters. Normal spaces leave word gaps, and newline characters start a new line.

For an interactive window with pan and zoom, use a desktop Python environment with a Matplotlib GUI backend:

```bash
python preview_text.py "Hello world"
```

The preview also supports custom fonts, size and spacing controls, and PNG, SVG, or PDF export:

```bash
python preview_text.py "HELLO" --height-mm 20 --letter-gap-mm 2 --output preview.svg
python preview_text.py "HELLO" --font path/to/ByteBounce.ttf --hide-travel --output preview.png
python preview_text.py --help
```

The preview flattens curved font outlines into polylines and preserves closed contours. It is a geometry visualization using the selected font; the original hardware demo uses ByteBounce and the robot scripts' existing layout conventions. Robot motion, kinematics, surface calibration, and contact behavior belong to the separate execution pipeline.

Run the preview tests with the same dependencies:

```bash
python -m unittest discover -s tests -v
```

### Robot environment prerequisites

The following prerequisites apply to `write_text.py` and `trajectory_demo.py`. They are separate from the standalone preview.

- Python with `numpy`, `matplotlib`, `roboticstoolbox-python`, and `spatialmath-python`.
- The motion generator and simulation visualizer packages used by the scripts, supplied separately with the original robotics environment.
- The Franka robot controller bindings used by the scripts for physical robot execution, also supplied separately.
- A copy of `ByteBounce.ttf` in the working directory. The font is referenced by both scripts but is not included here.

Install the general Python dependencies in your robotics environment:

```bash
python -m pip install numpy matplotlib roboticstoolbox-python spatialmath-python
```

The motion, simulation, and controller packages imported by the scripts are not included in this repository or installed by this command. Use the original robotics environment and its installation instructions; dependency versions are not pinned in this repository.

Set `COPYCADDER_MOTION_PACKAGE` to the Python import name of your installed motion and simulation package. It must provide `motion_generator.RuckigMotionGenerator` and, for simulation, `vizualizer.RtbVisualizer`. For physical execution, also set `COPYCADDER_CONTROLLER_PACKAGE` to the package providing `FrankaJointTrajectoryController`.

For example, in PowerShell, replace these placeholder names with the actual package names in your robotics environment:

```powershell
$env:COPYCADDER_MOTION_PACKAGE = "your_motion_package"
$env:COPYCADDER_CONTROLLER_PACKAGE = "your_controller_package"
```

### Explore in simulation

1. Open `write_text.py` and set `simulation = True` inside `main()`. **Both scripts currently default to `False`, which selects the physical robot controller.**
2. With the prerequisites available, run from the repository directory:

   ```bash
   python write_text.py
   ```

3. Enter a short word when prompted. In the current implementation, a space moves to the next line.
4. Review the generated trajectory information. Type `yes` at the execution prompt to run it.
5. At the subsequent `continue?` prompt, enter `exit` to finish. Any other response repeats the trajectory.

For a 2D preview without robot dependencies, use `preview_text.py` above. The original `visualize_letter("A")` helper remains available inside the robot environment.

### Physical robot setup

The physical path uses a Franka joint trajectory controller and a Panda kinematic model. Update the controller IP address for your lab, and establish the starting pose, tool orientation, and writing surface before execution. The paths are generated relative to the starting pose; negative tool-frame Z is used for pen lifts.

### Current motion settings

The following values are set in `main()` rather than exposed as command-line options:

| Setting | Current value |
| --- | --- |
| Letter scale | `0.03` (font-coordinate scale in meters) |
| Letter advance | `0.015 m` |
| Line advance | `0.03 m` |
| Pen lift | `0.02 m` |
| Relative velocity / acceleration / jerk factors | `0.04` / `0.02` / `0.02` |

## Current limitations

- The original robot scripts use straight-line glyph segments; curved font commands are not processed there. Their `font_family` argument does not override the hardcoded font file. The standalone preview supports flattened curves and an explicit `--font` option.
- Stroke simplification is present as a helper but is disabled in the robot drawing pipeline. Its `step` and `simplify_tolerance` arguments do not currently change the generated strokes.
- Empty input, leading spaces, and glyphs without usable strokes are not handled robustly by the original robot scripts. The standalone preview handles spacing and reports empty or unsupported input before plotting.
- Paper and tablet writing were part of the physical project; surface calibration and contact setup are not automated by these scripts.

The repository preserves the project implementation and its development context. Reproducing the physical demo requires the matching robot environment, font, and surface setup.
