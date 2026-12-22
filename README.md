# CopyCadder

**The Literate Robot — turning typed text into physical handwriting.**

CopyCadder is a robotics project that converts text into writing with a Franka robot, on both traditional paper and digital drawing tablets. It connects Python control, robot kinematics, and trajectory generation to take letters from a text prompt to a moving pen.

[![Franka robot writing letters on paper](assets/copycadder-demo.gif)](https://www.youtube.com/shorts/B7mohUzTktA?feature=share)

*Short preview at 1.5× playback speed.*

**[Watch the full demo and use cases →](https://www.youtube.com/shorts/B7mohUzTktA?feature=share)**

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

The scripts also include a Matplotlib helper for previewing a letter's strokes and callbacks that report execution progress.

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
| [`write_text.py`](write_text.py) | Annotated implementation of the text-to-writing pipeline; the starting point for exploring the code. |
| [`trajectory_demo.py`](trajectory_demo.py) | Original implementation with detailed function documentation and trajectory progress reporting. |

## Setup and usage

This repository contains the project scripts. The original robotics environment and font asset are required separately.

### Prerequisites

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

For a 2D stroke preview, call the included `visualize_letter("A")` helper from your Python environment. It still requires the imported robotics packages and font.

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

- The implementation uses straight-line glyph segments; curved font commands are not processed. The `font_family` argument does not override the hardcoded font file.
- Stroke simplification is present as a helper but is disabled in the drawing pipeline. The `step` and `simplify_tolerance` arguments do not currently change the generated strokes.
- Empty input, leading spaces, and glyphs without usable strokes are not handled robustly. Start with a short word supported by the font.
- Paper and tablet writing were part of the physical project; surface calibration and contact setup are not automated by these scripts.

The repository preserves the project implementation and its development context. Reproducing the physical demo requires the matching robot environment, font, and surface setup.
