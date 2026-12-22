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


# ------------------------------------------------------------
# Stroke simplification helper
# ------------------------------------------------------------
def simplify_stroke(stroke, tolerance=0.002):
    """
    Simplify a stroke using the Ramer‑Douglas‑Peucker algorithm.
    Removes low‑impact intermediate points.
    """
    if len(stroke) <= 2:
        return stroke

    first, last = stroke[0], stroke[-1]
    line_length = np.linalg.norm(last - first)

    # Avoid division by zero when the endpoints coincide.
    if line_length < 1e-10:
        return stroke

    dmax = 0
    index = 0

    # Compute perpendicular distances to the baseline
    for i in range(1, len(stroke) - 1):
        d = np.abs(np.cross(last - first, first - stroke[i])) / line_length
        if d > dmax:
            dmax = d
            index = i

    # Recursively simplify segments
    if dmax > tolerance:
        left = simplify_stroke(stroke[:index + 1], tolerance)
        right = simplify_stroke(stroke[index:], tolerance)
        return np.vstack([left[:-1], right])
    else:
        # Keep only endpoints
        return np.array([first, last])

# -------------------------------------------------------------
# Convert a letter into a list of 2D stroke polylines
# Extract straight-line font segments, scale them, and flip the Y axis.
# -------------------------------------------------------------

def get_letter_strokes(letter, scale=0.05, step=1, font_family="DejaVu Sans", simplify_tolerance=0.002):
    """
    Extract straight-line strokes from ByteBounce.ttf, then scale and flip Y.

    Curve and contour-closing commands are skipped. The step, font_family,
    and simplify_tolerance arguments are currently unused; no subsampling
    or simplification is applied.
    """
    fp = FontProperties(fname="ByteBounce.ttf")
    tp = TextPath((0, 0), letter, size=1.0, prop=fp)

    verts = tp.vertices
    codes = tp.codes

    strokes = []
    current = []

    # Parse TextPath commands
    for i, code in enumerate(codes):
        v = verts[i]

        if code == 1:  # MOVETO
            if len(current) > 0:
                strokes.append(np.array(current))
            current = [v]

        elif code == 2:  # LINETO
            current.append(v)
        # CURVE3, CURVE4, and CLOSEPOLY commands are skipped.

    # Push last stroke
    if len(current) > 0:
        strokes.append(np.array(current))

    # Post‑processing (scaling + Y‑flip)
    processed = []
    for s in strokes:
        if len(s) > 1:
            s_scaled = s * scale

            # Flip vertically so letters draw upright
            s_scaled[:, 1] *= -1

            processed.append(s_scaled)

    return processed

# -------------------------------------------------------------
# Convert 2D letter strokes into a full 3D SE3 drawing trajectory
# Adds pen-lifts and proper ordering between strokes.
# -------------------------------------------------------------

def letter_to_se3_trajectory(letter, start_se3: SE3, scale=0.05, step=1,
                             z_lift=0.01, font_family="DejaVu Sans",
                             simplify_tolerance=0.002):
    """
    Convert a letter into SE3 drawing poses with pen lifts between strokes.

    The first and last poses are at drawing height. Negative tool-frame Z
    is assumed to lift the pen. The step, font_family, and simplify_tolerance
    arguments are currently unused by the stroke extractor.
    """
    strokes_2d = get_letter_strokes(letter, scale=scale, step=step,
                                     font_family=font_family,
                                     simplify_tolerance=simplify_tolerance)

    if len(strokes_2d) == 0:
        return []

    # Normalize letter so first stroke begins at (0,0)
    root_offset = strokes_2d[0][0]
    for i in range(len(strokes_2d)):
        strokes_2d[i] = strokes_2d[i] - root_offset

    full_path = []

    for stroke_idx, stroke in enumerate(strokes_2d):

        # Handle inter‑stroke pen lifting
        if stroke_idx > 0:
            x_prev, y_prev = strokes_2d[stroke_idx - 1][-1]
            x_next, y_next = stroke[0]

            end_pose = start_se3 * SE3.Tx(x_prev) * SE3.Ty(y_prev)
            lift_pose = end_pose * SE3.Tz(-z_lift)
            move_pose = start_se3 * SE3.Tx(x_next) * SE3.Ty(y_next) * SE3.Tz(-z_lift)
            lower_pose = start_se3 * SE3.Tx(x_next) * SE3.Ty(y_next)

            full_path.extend([end_pose, lift_pose, move_pose, lower_pose])

        # Draw stroke
        for (x, y) in stroke:
            full_path.append(start_se3 * SE3.Tx(x) * SE3.Ty(y))

    return full_path

# -------------------------------------------------------------
# Quick matplotlib visualization for debugging letter strokes
# -------------------------------------------------------------

def visualize_letter(letter, scale=0.05, step=1, font_family="DejaVu Sans", simplify_tolerance=0.002):
    """
    Show extracted strokes for debugging.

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
        plt.scatter(xs[0], ys[0], color='red', s=60, marker='x')  # stroke start

    plt.title(f"Preview of '{letter}' Path")
    plt.axis("equal")
    plt.legend()
    plt.grid(True)
    plt.show()


# ------------------------------------------------------------
# Main execution script
# ------------------------------------------------------------
def main():
    np.set_printoptions(precision=4, suppress=True)

    simulation = False
    panda_rtb_model = rtb.models.Panda()

    # Simulation vs real robot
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

    # Trajectory scaling factors
    relative_vel_factor = 0.04
    relative_acc_factor = 0.02
    relative_jerk_factor = 0.02

    motion_generator = RuckigMotionGenerator()

    # Starting pose
    se3_start = panda_rtb_model.fkine(q_start)

    # User input
    text_to_draw = input("Enter Text: ")
    print(f"Drawing text: '{text_to_draw}'")

    all_se3_targets = []
    current_offset = SE3()

    letter_scale = 0.03
    simplify_tolerance = 0.002
    count = 0

    # Iterate letters
    for letter in text_to_draw:

        # Handle spaces (move to new baseline)
        if letter == " ":
            print("Moving to next line")
            current_offset = current_offset * SE3.Tx(-0.015 * count) * SE3.Ty(0.03)

            all_se3_targets.append(all_se3_targets[-1] * SE3.Tz(-0.02))
            all_se3_targets.append(all_se3_targets[-2] * SE3.Tz(-0.02) * current_offset)

            count = 0
            continue

        print(f"Generating trajectory for letter '{letter}'")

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

        # Pen lift between letters
        all_se3_targets.append(all_se3_targets[-1] * SE3.Tz(-0.02))
        all_se3_targets.append(all_se3_targets[-2] * SE3.Tz(-0.02) * SE3.Tx(0.015))

        # Letter spacing
        current_offset = current_offset * SE3.Tx(0.015)
        count += 1

    # Lift and return to the starting drawing pose.
    all_se3_targets.append(all_se3_targets[-1] * SE3.Tz(-0.02))
    all_se3_targets.append(se3_start * SE3.Tz(-0.02))
    all_se3_targets.append(se3_start)

    print(f"Total waypoints: {len(all_se3_targets)}")
    print("Calculating combined cartesian trajectory...")

    combined_cartesian_traj = []
    se3_current = se3_start

    # Compute motion between each waypoint
    for i, se3_target in enumerate(all_se3_targets):
        if i % 50 == 0:
            print(f"Processing waypoint {i+1}/{len(all_se3_targets)}")

        cart_traj, dt = motion_generator.calculate_cartesian_pose_trajectory(
            se3_current, se3_target,
            relative_vel_factor, relative_acc_factor, relative_jerk_factor
        )

        combined_cartesian_traj.extend(cart_traj)
        se3_current = se3_target

    print("Converting cartesian trajectory to joint trajectory...")
    q_traj = motion_generator.cartesian_pose_to_joint_trajectory(
        panda_rtb_model, q_start, combined_cartesian_traj
    )

    print(f"Ready to execute trajectory with {len(q_traj)} points")

    # One confirmation prompt
    yes_or_else = input("Execute trajectory? Type [yes]\n")
    if yes_or_else != "yes":
        print("User cancelled execution.")
        return robot

    # Progress callback
    def trajectory_callback(index):
        if index % 50 == 0:
            print(f"Progress: {index}/{len(q_traj)}")

    robot.set_trajectory_callback(trajectory_callback)

    inp = ""
    while inp != "exit":
        robot.run_joint_trajectory(q_traj, dt)
        inp = input("continue?")

    print("Drawing complete!")
    return robot


# ------------------------------------------------------------
# Script entry
# ------------------------------------------------------------
if __name__ == "__main__":
    robot = main()
    robot.stop()
