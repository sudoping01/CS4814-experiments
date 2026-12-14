import math

# Open gripper initially
res_open = open_gripper()
print("open_gripper:", res_open.ok, res_open.error)

# Localize the middle drawer handle
loc = localize_object("middle drawer handle", camera_name="agentview")
if not loc.ok:
    loc = localize_object("middle handle", camera_name="agentview")
if not loc.ok:
    loc = localize_object("drawer handle", camera_name="agentview")
if not loc.ok:
    loc = localize_object("drawer", camera_name="agentview")

print("localization:", loc.ok, loc.error if not loc.ok else "success")

if loc.ok:
    pts = loc.point_cloud.points
    zs = [float(p[2]) for p in pts]
    z_min, z_max = min(zs), max(zs)
    
    # If point cloud spans multiple handles, isolate the middle layer by Z range
    if (z_max - z_min) > 0.10:
        mid_pts = [p for p in pts if (z_min + (z_max - z_min) * 0.3) <= float(p[2]) <= (z_min + (z_max - z_min) * 0.7)]
        if mid_pts:
            pts = mid_pts
            
    xs = [float(p[0]) for p in pts]
    ys = [float(p[1]) for p in pts]
    zs = [float(p[2]) for p in pts]

    x_c = sum(xs) / len(xs)
    y_c = sum(ys) / len(ys)
    z_c = sum(zs) / len(zs)

    state = get_robot_state()
    downward = state.end_effector_poses["primary"].quaternion_wxyz

    # Approach from above
    pregrasp_pose = Pose(
        position=(x_c, y_c, z_c + 0.15),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res_pregrasp = move_to_pose(pregrasp_pose, tolerance=0.025, max_steps=400)
    print("pregrasp:", res_pregrasp.ok, res_pregrasp.error)

    if res_pregrasp.ok:
        # Lower to grasp handle
        grasp_pose = Pose(
            position=(x_c, y_c, z_c),
            quaternion_wxyz=downward,
            frame="robot_base",
        )
        res_grasp_pose = move_to_pose(grasp_pose, tolerance=0.02, max_steps=350)
        print("move_to_handle:", res_grasp_pose.ok, res_grasp_pose.error)

        if res_grasp_pose.ok:
            # Grasp the handle
            res_close = close_gripper()
            print("close_gripper:", res_close.ok, res_close.error)

            # Pull drawer open in steps along -Y direction
            cur_pos = list(get_robot_state().end_effector_poses["primary"].position)
            for pull_idx in range(3):
                target_y = cur_pos[1] - 0.08
                pull_pose = Pose(
                    position=(cur_pos[0], target_y, cur_pos[2]),
                    quaternion_wxyz=downward,
                    frame="robot_base",
                )
                res_pull = move_to_pose(pull_pose, tolerance=0.025, max_steps=350)
                print(f"pull_step_{pull_idx}:", res_pull.ok, res_pull.error)
                if res_pull.ok:
                    cur_pos[1] = target_y

            # Release gripper
            res_release = open_gripper()
            print("open_gripper_end:", res_release.ok, res_release.error)
