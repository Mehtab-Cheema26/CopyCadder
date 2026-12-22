from importlib import import_module
import os

import roboticstoolbox as rtb
from spatialmath import SE3
import numpy as np
from matplotlib.textpath import TextPath
from matplotlib.font_manager import FontProperties
import matplotlib.pyplot as plt

motion_package = os.environ.get("COPYCADDER_MOTION_PACKAGE")
if not motion_package:
    raise RuntimeError(
        "Set COPYCADDER_MOTION_PACKAGE to your installed motion and simulation package."
    )
RuckigMotionGenerator = import_module(
    f"{motion_package}.motion_generator"
).RuckigMotionGenerator


def simplify_stroke(stroke, tolerance=0.002):
    """
    Simplify a stroke using Ramer-Douglas-Peucker algorithm.
    Removes points that don't significantly change the path shape.

    Args:
        stroke: Nx2 array of points
        tolerance: Maximum distance a point can be from the simplified line (meters)

    Returns:
        Simplified Nx2 array
    """
    if len(stroke) <= 2:
        return stroke

    # Find point with maximum distance from line between first and last
    first, last = stroke[0], stroke[-1]

    # Check if first and last are the same point (avoid division by zero)
    line_length = np.linalg.norm(last - first)
    if line_length < 1e-10:
        return stroke  # Keep all points if start and end are same

    dmax = 0
    index = 0

    for i in range(1, len(stroke) - 1):
        # Calculate perpendicular distance from point to line
        d = np.abs(np.cross(last - first, first - stroke[i])) / line_length
        if d > dmax:
            dmax = d
            index = i

    # If max distance is greater than tolerance, recursively simplify
    if dmax > tolerance:
        # Recursive call on both halves
        left = simplify_stroke(stroke[:index+1], tolerance)
        right = simplify_stroke(stroke[index:], tolerance)
        # Combine results (excluding duplicate point at index)
        result = np.vstack([left[:-1], right])
    else:
        # If max distance is small enough, just keep endpoints
        result = np.array([first, last])

    return result


def get_letter_strokes(letter, scale=0.05, step=1, font_family="DejaVu Sans", simplify_tolerance=0.002):
    """
    Extract straight-line strokes from ByteBounce.ttf, then scale and flip Y.

    Curve and contour-closing commands are skipped. No subsampling or
    simplification is applied.

    Args:
        letter: Single character to convert
        scale: Scale factor for the letter size
        step: Currently unused.
        font_family: Currently unused; the font file is fixed to ByteBounce.ttf.
        simplify_tolerance: Currently unused.

    Returns:
        List of strokes, where each stroke is an Nx2 numpy array
    """
    fp = FontProperties(fname="ByteBounce.ttf")
    tp = TextPath((0, 0), letter, size=1.0, prop=fp)

    verts = tp.vertices
    codes = tp.codes

    strokes = []
    current = []

    for i, code in enumerate(codes):
        v = verts[i]

        if code == 1:  # MOVETO - start new stroke
            if len(current) > 0:
                strokes.append(np.array(current))
            current = [v]

        elif code == 2:  # LINETO - straight line
            current.append(v)

        # CURVE3, CURVE4, and CLOSEPOLY commands are skipped.

    if len(current) > 0:
        strokes.append(np.array(current))

    # Scale strokes
    processed = []
    for s in strokes:
        if len(s) > 1:  # Need at least 2 points for a valid stroke
            s_scaled = s * scale

            # Flip vertically so letters draw upright.
            s_scaled[:, 1] *= -1
            processed.append(s_scaled)

    return processed


def letter_to_se3_trajectory(
    letter,
    start_se3: SE3,
    scale=0.05,
    step=1,
    z_lift=0.01,
    font_family="DejaVu Sans",
    simplify_tolerance=0.002
):
    """
    Convert a letter to a full SE3 trajectory with pen lifts between strokes.

    The first and last poses are at drawing height. Negative tool-frame Z
    is assumed to lift the pen.

    Args:
        letter: Character to draw
        start_se3: Starting SE3 pose
        scale: Letter size scaling
        step: Currently unused by the stroke extractor.
        z_lift: Pen lift distance along negative tool-frame Z (meters).
        font_family: Currently unused by the stroke extractor.
        simplify_tolerance: Currently unused by the stroke extractor.

    Returns:
        List of SE3 poses for the complete drawing path
    """
    # Get letter strokes
    strokes_2d = get_letter_strokes(letter, scale=scale, step=step,
                                     font_family=font_family,
                                     simplify_tolerance=simplify_tolerance)

    if len(strokes_2d) == 0:
        return []

    # Normalize the letter so its first stroke begins at (0, 0).
    root_offset = strokes_2d[0][0]
    for i in range(len(strokes_2d)):
        strokes_2d[i] = strokes_2d[i] - root_offset

    full_path = []

    for stroke_idx, stroke in enumerate(strokes_2d):

        # If not the first stroke, lift → move → lower
        if stroke_idx > 0:
            # Previous stroke end
            x_prev, y_prev = strokes_2d[stroke_idx - 1][-1]
            # Next stroke start
            x_next, y_next = stroke[0]

            # 1. End of previous stroke at drawing height
            end_pose = start_se3 * SE3.Tx(x_prev) * SE3.Ty(y_prev)

            # 2. Lift straight up (Z-down tool frame → negative Z lifts)
            lift_pose = end_pose * SE3.Tz(-z_lift)

            # 3. Move above start of next stroke (still in lifted Z)
            move_pose = start_se3 * SE3.Tx(x_next) * SE3.Ty(y_next) * SE3.Tz(-z_lift)

            # 4. Lower the pen to drawing height.
            lower_pose = start_se3 * SE3.Tx(x_next) * SE3.Ty(y_next)

            full_path.extend([end_pose, lift_pose, move_pose, lower_pose])

        # Draw the stroke
        for (x, y) in stroke:
            pose = start_se3 * SE3.Tx(x) * SE3.Ty(y)
            full_path.append(pose)


    return full_path


def visualize_letter(letter, scale=0.05, step=1, font_family="DejaVu Sans", simplify_tolerance=0.002):
    """
    Visualize the 2D path that will be drawn.

    The step, font_family, and simplify_tolerance arguments are currently
    unused by the stroke extractor.
    """
    strokes = get_letter_strokes(letter, scale=scale, step=step,
                                  font_family=font_family,
                                  simplify_tolerance=simplify_tolerance)
    if not strokes:
        print("No points to display.")
        return

    plt.figure(figsize=(6, 6))
    for i, stroke in enumerate(strokes):
        xs, ys = stroke[:, 0], stroke[:, 1]
        plt.plot(xs, ys, marker='o', markersize=3, label=f'Stroke {i+1} ({len(stroke)} pts)')
        # Mark start of each stroke
        plt.scatter(xs[0], ys[0], color='red', s=60, marker='x')

    plt.title(f"Preview of '{letter}' Path\nTotal waypoints: {sum(len(s) for s in strokes)}")
    plt.axis("equal")
    plt.legend()
    plt.grid(True)
    plt.show()


def main():
    np.set_printoptions(precision=4, suppress=True)

    simulation = False
    panda_rtb_model = rtb.models.Panda()

    if simulation:
        RtbVisualizer = import_module(f"{motion_package}.vizualizer").RtbVisualizer
        q_start = panda_rtb_model.qr
        robot = RtbVisualizer(panda_rtb_model, q_start)
    else:
        controller_package = os.environ.get("COPYCADDER_CONTROLLER_PACKAGE")
        if not controller_package:
            raise RuntimeError(
                "Set COPYCADDER_CONTROLLER_PACKAGE to your installed Franka controller package."
            )
        controller_bindings = import_module(controller_package)
        robot = controller_bindings.FrankaJointTrajectoryController("192.168.1.107")
        robot.setupSignalHandler()
        q_start = robot.get_current_joint_positions()

    relative_vel_factor = 0.04
    relative_acc_factor = 0.02
    relative_jerk_factor = 0.02

    motion_generator = RuckigMotionGenerator()

    # Get starting pose
    se3_start = panda_rtb_model.fkine(q_start)

    # Define text to draw
    text_to_draw = input("Enter Text: ")

    print(f"Drawing text: '{text_to_draw}'")

    # Generate SE3 trajectory for each letter
    all_se3_targets = []
    current_offset = SE3()  # Start with no offset

    # Adjustable parameters
    letter_scale = .03  # Font-coordinate scale in meters.
    simplify_tolerance = 0.002  # Currently unused by the stroke extractor.
    count = 0

    for letter in text_to_draw:

        if letter == " ":
            print("Moving to next line")
            current_offset = current_offset * SE3.Tx(-0.015*count) * SE3.Ty(0.03)

            all_se3_targets.append(all_se3_targets[-1] * SE3.Tz(-.02))

            all_se3_targets.append(all_se3_targets[-2] * SE3.Tz(-.02) * current_offset)

            count = 0
            continue

        print(f"Generating trajectory for letter '{letter}'")

        # Get trajectory for this letter relative to current offset
        letter_se3_poses = letter_to_se3_trajectory(
            letter,
            se3_start * current_offset,
            scale=letter_scale,
            step=1,
            z_lift=0.02,
            font_family="DejaVu Sans",
            simplify_tolerance=simplify_tolerance
        )

        all_se3_targets.extend(letter_se3_poses)

        # Pen lift between letters.
        all_se3_targets.append(all_se3_targets[-1] * SE3.Tz(-.02))
        all_se3_targets.append(all_se3_targets[-2] * SE3.Tz(-.02)* SE3.Tx(0.015))


        # Move offset for next letter (spacing between letters)

        current_offset = current_offset * SE3.Tx(0.015)  # Advance 1.5 cm per letter.
        count += 1
    # Lift and return to the starting drawing pose.
    all_se3_targets.append(all_se3_targets[-1] * SE3.Tz(-.02))
    all_se3_targets.append(se3_start * SE3.Tz(-.02))
    all_se3_targets.append(se3_start)
    print(f"Total waypoints: {len(all_se3_targets)}")

    # Calculate a combined Cartesian trajectory through all waypoints.
    print("Calculating combined cartesian trajectory...")
    combined_cartesian_traj = []
    se3_current = se3_start

    for i, se3_target in enumerate(all_se3_targets):
        if i % 50 == 0:
            print(f"Processing waypoint {i+1}/{len(all_se3_targets)}")

        cartesian_traj, dt = motion_generator.calculate_cartesian_pose_trajectory(
            se3_current, se3_target,
            relative_vel_factor, relative_acc_factor, relative_jerk_factor
        )
        combined_cartesian_traj.extend(cartesian_traj)
        se3_current = se3_target

    print(f"Converting {len(combined_cartesian_traj)} cartesian poses to joint trajectory...")
    # Convert entire path to joint space at once
    q_traj = motion_generator.cartesian_pose_to_joint_trajectory(
        panda_rtb_model, q_start, combined_cartesian_traj
    )

    # Run on robot (sim or real)
    print(f"\nReady to execute single trajectory with {len(q_traj)} points")

    # Ask once for all trajectories
    yes_or_else = input(f"Execute trajectory? Type [yes] then press enter\n")
    if yes_or_else != "yes":
        print("User did not type [yes], stopping execution")
        return robot

    print(f"Executing complete drawing trajectory...")

    def trajectory_callback(index):
        if index % 50 == 0:  # Print less frequently
            print(f"Progress: {index}/{len(q_traj)} ({100*index//len(q_traj)}%)")

    robot.set_trajectory_callback(trajectory_callback)

    inp = ""
    while inp != "exit":
        robot.run_joint_trajectory(q_traj, dt)
        inp = input("continue?")

    print("Drawing complete!")
    return robot


if __name__ == "__main__":
    robot = main()
    robot.stop()
