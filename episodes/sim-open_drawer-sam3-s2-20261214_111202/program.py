# Open gripper before approach
res_open = open_gripper()
print("open_gripper:", res_open.ok)

# Localize the middle drawer handle
target = localize_object("middle drawer handle", camera_name="agentview")
if not target.ok:
    target = localize_object("middle handle", camera_name="agentview")
if not target.ok:
    target = localize_object("drawer handle", camera_name="agentview")

print("localize target:", target.ok)

if target.ok:
    pts = target.point_cloud.points
    xs = sorted([float(p[0]) for p in pts])
    ys = sorted([float(p[1]) for p in pts])
    zs = sorted([float(p[2]) for p in pts])
    n = len(pts)

    handle_x = xs[n // 2]
    handle_y = ys[n // 2]
    handle_z = zs[n // 2]

    dx = xs[-1] - xs[0]
    dy = ys[-1] - ys[0]

    # Orientation: if handle extends along X, fingers close along Y -> rpy [180, 0, 0]
    # If handle extends along Y, fingers close along X -> rpy [180, 0, 90]
    rpy = [180, 0, 0] if dx >= dy else [180, 0, 90]

    # Approach from above
    pre_grasp = {
        "position": [handle_x, handle_y, handle_z + 0.12],
        "rpy_deg": rpy,
        "frame": "robot_base",
    }
    res_pre = move_to_pose(pre_grasp, tolerance=0.025, max_steps=400)
    print("pre_grasp:", res_pre.ok)

    # Move down to grasp handle
    grasp_pose = {
        "position": [handle_x, handle_y, handle_z],
        "rpy_deg": rpy,
        "frame": "robot_base",
    }
    res_grasp = move_to_pose(grasp_pose, tolerance=0.02, max_steps=350)
    print("grasp:", res_grasp.ok)

    # Close gripper onto handle
    res_close = close_gripper()
    print("close_gripper:", res_close.ok)

    # Localize cabinet structure to determine drawer opening direction
    cabinet = localize_object("drawer", camera_name="agentview")
    pull_dx = 0.0
    pull_dy = -0.25

    if cabinet.ok:
        cab_x = cabinet.geometry.pose.position[0]
        cab_y = cabinet.geometry.pose.position[1]
        if handle_y < cab_y - 0.03:
            pull_dy = -0.25
        elif handle_y > cab_y + 0.03:
            pull_dy = 0.25
        elif handle_x > cab_x + 0.03:
            pull_dx = 0.25
            pull_dy = 0.0
        elif handle_x < cab_x - 0.03:
            pull_dx = -0.25
            pull_dy = 0.0

    # Pull drawer open in incremental steps
    curr_state = get_robot_state()
    curr_pos = curr_state.end_effector_poses["primary"].position

    for step_idx in range(3):
        frac = (step_idx + 1) / 3.0
        target_pos = [
            curr_pos[0] + pull_dx * frac,
            curr_pos[1] + pull_dy * frac,
            curr_pos[2],
        ]
        pull_pose = {
            "position": target_pos,
            "rpy_deg": rpy,
            "frame": "robot_base",
        }
        res_pull = move_to_pose(pull_pose, tolerance=0.03, max_steps=300)
        print("pull_step", step_idx + 1, ":", res_pull.ok)

    # Release handle after pulling open
    res_rel = open_gripper()
    print("open_gripper:", res_rel.ok)
