import math

# Step 1: Open the gripper before approaching
res_open = open_gripper()
print("open_gripper:", res_open.ok, res_open.error)

# Step 2: Localize the middle drawer handle
target = localize_object("middle drawer handle", camera_name="agentview")
print("localize_middle_handle:", target.ok, target.error)

if not target.ok:
    target = localize_object("drawer handle", camera_name="agentview")
    print("localize_drawer_handle_fallback:", target.ok, target.error)

if target.ok:
    points = target.point_cloud.points
    zs = sorted([float(p[2]) for p in points])
    z_min, z_max = zs[0], zs[-1]

    # Filter for middle handle if points span multiple handles
    if z_max - z_min > 0.08:
        mid_z = (z_min + z_max) / 2.0
        valid_points = [p for p in points if abs(p[2] - mid_z) < 0.035]
        if not valid_points:
            valid_points = points
    else:
        valid_points = points

    xs = [float(p[0]) for p in valid_points]
    ys = [float(p[1]) for p in valid_points]
    zs = [float(p[2]) for p in valid_points]

    hx = sum(xs) / len(xs)
    hy = sum(ys) / len(ys)
    hz = sum(zs) / len(zs)

    state = get_robot_state()
    quat = state.end_effector_poses["primary"].quaternion_wxyz

    # Move to pre-grasp pose above the handle
    pregrasp_pose = Pose(
        position=(hx, hy, hz + 0.15),
        quaternion_wxyz=quat,
        frame="robot_base",
    )
    res_pregrasp = move_to_pose(pregrasp_pose, tolerance=0.025, max_steps=400)
    print("move_to_pregrasp:", res_pregrasp.ok, res_pregrasp.error)

    if res_pregrasp.ok:
        # Move down to handle level
        grasp_pose = Pose(
            position=(hx, hy, hz),
            quaternion_wxyz=quat,
            frame="robot_base",
        )
        res_grasp = move_to_pose(grasp_pose, tolerance=0.02, max_steps=350)
        print("move_to_grasp:", res_grasp.ok, res_grasp.error)

        if res_grasp.ok:
            # Grasp the handle
            res_close = close_gripper()
            print("close_gripper:", res_close.ok, res_close.error)

            if res_close.ok:
                # Pull the drawer open along +Y in incremental steps
                for step_idx in range(1, 4):
                    target_y = hy + step_idx * 0.08
                    state = get_robot_state()
                    curr_pos = state.end_effector_poses["primary"].position
                    pull_pose = Pose(
                        position=(curr_pos[0], target_y, curr_pos[2]),
                        quaternion_wxyz=quat,
                        frame="robot_base",
                    )
                    res_pull = move_to_pose(pull_pose, tolerance=0.03, max_steps=300)
                    print("pull_step_", step_idx, ":", res_pull.ok, res_pull.error)
                    if not res_pull.ok:
                        break

                # Release the handle
                res_release = open_gripper()
                print("open_gripper_after_pull:", res_release.ok, res_release.error)
