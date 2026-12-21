import roboticstoolbox as rtb
from spatialmath import SE3
from csc376_franky.motion_generator import RuckigMotionGenerator
import numpy as np
from matplotlib.textpath import TextPath
from matplotlib.font_manager import FontProperties
import matplotlib.pyplot as plt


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
            index = iwhat 
    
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
    Extract letter strokes from font, approximating curves with line segments.
    
    Args:
        letter: Single character to convert
        scale: Scale factor for the letter size
        step: Step size for subsampling points (applied before simplification)
        font_family: Font to use (e.g., "DejaVu Sans", "Arial")
        simplify_tolerance: Tolerance for path simplification (meters, after scaling)
    as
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

        # elif code == 3:  # CURVE3 - quadratic Bezier curve
        #     # Approximate curve with straight line segments
        #     if len(current) > 0:
        #         last = current[-1]
        #         # For quadratic Bezier: P(t) = (1-t)²P₀ + 2(1-t)tP₁ + t²P₂
        #         # v is the control point, next vertex is the end point
        #         if i + 1 < len(verts):
        #             control = v
        #             end = verts[i + 1]
        #             # Sample 6 points along the curve
        #             for t in np.linspace(0, 1, 6)[1:]:  # Skip t=0
        #                 p = (1-t)**2 * last + 2*(1-t)*t*control + t**2*end
        #                 current.append(p)

        # elif code == 4:  # CURVE4 - cubic Bezier curve
        #     # Approximate curve with straight line segments
        #     if len(current) > 0:
        #         last = current[-1]
        #         # For cubic Bezier: P(t) = (1-t)³P₀ + 3(1-t)²tP₁ + 3(1-t)t²P₂ + t³P₃
        #         if i + 2 < len(verts):
        #             control1 = v
        #             control2 = verts[i + 1]
        #             end = verts[i + 2]
        #             # Sample 8 points along the curve
        #             for t in np.linspace(0, 1, 8)[1:]:
        #                 p = ((1-t)**3 * last + 
        #                      3*(1-t)**2*t * control1 + 
        #                      3*(1-t)*t**2 * control2 + 
        #                      t**3 * end)
        #                 current.append(p)

        # Ignore CLOSEPOLY (79) to avoid unwanted jumps

    if len(current) > 0:
        strokes.append(np.array(current))

    # Scale strokes 
    processed = []
    for s in strokes:
        if len(s) > 1:  # Need at least 2 points for a valid stroke
            s_scaled = s * scale

            # ----- fix mirrored letters -----
            s_scaled[:, 1] *= -1
            # --------------------------------

            # Apply simplification to reduce waypoints
            # if simplify_tolerance > 0 and len(s_scaled) > 2:
            #     s_simplified = simplify_stroke(s_scaled, tolerance=simplify_tolerance)
            #     # Make sure we still have at least 2 points after simplification
            #     if len(s_simplified) >= 2:
            #         processed.append(s_simplified)
            #     else:
            #         processed.append(s_scaled)  # Keep original if simplification failed
            # else:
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
    
    Args:
        letter: Character to draw
        start_se3: Starting SE3 pose
        scale: Letter size scaling
        step: Point subsampling (applied before simplification)
        z_lift: How much to lift pen between strokes (meters)
        font_family: Font family to use
        simplify_tolerance: Path simplification tolerance (meters after scaling)
    
    Returns:
        List of SE3 poses for the complete drawing path
    """
    # Get letter strokes
    strokes_2d = get_letter_strokes(letter, scale=scale, step=step, 
                                     font_family=font_family, 
                                     simplify_tolerance=simplify_tolerance)

    if len(strokes_2d) == 0:
        return []

    # Center strokes at origin
    root_offset = strokes_2d[0][0]
    for i in range(len(strokes_2d)):
        strokes_2d[i] = strokes_2d[i] - root_offset

    full_path = []
    
    # Get the current z position from start_se3
    current_z = 0.0  # Relative to start_se3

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

            # 4. Lower pen back to exact stroke height (NO extra offsets!)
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
        from csc376_franky.vizualizer import RtbVisualizer
        q_start = panda_rtb_model.qr
        robot = RtbVisualizer(panda_rtb_model, q_start)
    else:
        import csc376_bind_franky
        robot = csc376_bind_franky.FrankaJointTrajectoryController("192.168.1.107")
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
    
    # Optional: visualize first letter to see waypoint reduction
    # visualize_letter(text_to_draw[0], scale=0.05, simplify_tolerance=0.002)
    
    # Generate SE3 trajectory for each letter
    all_se3_targets = []
    current_offset = SE3()  # Start with no offset
    
    # Adjustable parameters
    letter_scale = .03  # 5cm tall letters
    simplify_tolerance = 0.002  # 2mm tolerance for simplification (smaller = more detail)
    min_y = 0
    difference = 0
    count = 0
    
    for letter_idx, letter in enumerate(text_to_draw):
        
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

        # if letter_idx == 1:
        #     for i in range(len(letter_se3_poses)):
        #         letter_se3_poses[i] = letter_se3_poses[i] * SE3.Ty(0.01)
        # if len(text_to_draw) == letter_idx -1
        # if letter_idx + 1 < len(text_to_draw) and text_to_draw[letter_idx + 1] == " ":
        #     continue

        all_se3_targets.append(all_se3_targets[-1] * SE3.Tz(-.02))
        all_se3_targets.append(all_se3_targets[-2] * SE3.Tz(-.02)* SE3.Tx(0.015))
        

        
        # Move offset for next letter (spacing between letters)
    
        current_offset = current_offset * SE3.Tx(0.015) # 6cm spacing
        # current_offset = current_offset * SE3.Ty(difference) # align with other letters -------------------------------------------------------
        count += 1
    all_se3_targets.append(all_se3_targets[-1] * SE3.Tz(-.02))
    all_se3_targets.append(se3_start * SE3.Tz(-.02))
    all_se3_targets.append(se3_start)
    print(f"Total waypoints: {len(all_se3_targets)}")
    
    # Calculate single combined trajectory instead of many small ones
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
