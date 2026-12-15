res_open = open_gripper()
print("open_gripper:", res_open.ok, res_open.error)

loc = localize_object("middle drawer handle", camera_name="agentview")
if not loc.ok:
    loc = localize_object("drawer handle", camera_name="agentview")
if not loc.ok:
    loc = localize_object("drawer", camera_name="agentview")
print("localize:", loc.ok, loc.error)

if loc.ok:
    pts = loc.point_cloud.points
    zs = [p[2] for p in pts]
    z_min = min(zs)
    z_max = max(zs)

    if (z_max - z_min) > 0.08:
        mid_z_min = z_min + 0.33 * (z_max - z_min)
        mid_z_max = z_min + 0.67 * (z_max - z_min)
        mid_pts = [p for p in pts if mid_z_min <= p[2] <= mid_z_max]
        if len(mid_pts) > 0:
            pts = mid_pts

    n = len(pts)
    cx = sum(p[0] for p in pts) / n
    cy = sum(p[1] for p in pts) / n
    cz = sum(p[2] for p in pts) / n

    state = get_robot_state()
    downward = state.end_effector_poses["primary"].quaternion_wxyz

    pregrasp = Pose(
        position=(cx, cy, cz + 0.15),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res_pre = move_to_pose(pregrasp, tolerance=0.025, max_steps=450)
    print("pregrasp:", res_pre.ok, res_pre.error)

    if res_pre.ok:
        grasp_pose = Pose(
            position=(cx, cy, cz),
            quaternion_wxyz=downward,
            frame="robot_base",
        )
        res_grasp = move_to_pose(grasp_pose, tolerance=0.02, max_steps=350)
        print("grasp:", res_grasp.ok, res_grasp.error)

        if res_grasp.ok:
            res_close = close_gripper()
            print("close:", res_close.ok, res_close.error)

            for step_idx in range(4):
                st = get_robot_state()
                curr_p = st.end_effector_poses["primary"].position
                pull_pose = Pose(
                    position=(curr_p[0], curr_p[1] - 0.05, curr_p[2]),
                    quaternion_wxyz=downward,
                    frame="robot_base",
                )
                res_pull = move_to_pose(pull_pose, tolerance=0.025, max_steps=300)
                print("pull step " + str(step_idx) + ":", res_pull.ok, res_pull.error)
                if not res_pull.ok:
                    break

            res_rel = open_gripper()
            print("release:", res_rel.ok, res_rel.error)
