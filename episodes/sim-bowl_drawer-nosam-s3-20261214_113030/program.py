import math

# 1. Open gripper
res = open_gripper()
print("open_gripper:", res.ok, res.error)

# 2. Localize black bowl
res_bowl = localize_object("black bowl", camera_name="agentview")
if not res_bowl.ok:
    res_bowl = localize_object("bowl", camera_name="agentview")
print("localize bowl:", res_bowl.ok, res_bowl.error)

if res_bowl.ok:
    points = res_bowl.point_cloud.points
    xs = sorted([float(p[0]) for p in points])
    ys = sorted([float(p[1]) for p in points])
    zs = sorted([float(p[2]) for p in points])
    n = len(points)
    bowl_x = xs[n // 2]
    bowl_y = ys[n // 2]
    bowl_z_top = zs[int(n * 0.85)]

    state = get_robot_state()
    quat_down = state.end_effector_poses["primary"].quaternion_wxyz

    # Pre-grasp above bowl
    pregrasp_pose = Pose(
        position=(bowl_x, bowl_y, bowl_z_top + 0.15),
        quaternion_wxyz=quat_down,
        frame="robot_base",
    )
    res = move_to_pose(pregrasp_pose, tolerance=0.025, max_steps=400)
    print("pregrasp_bowl:", res.ok, res.error)

    if res.ok:
        grasp_pose = Pose(
            position=(bowl_x, bowl_y, bowl_z_top - 0.015),
            quaternion_wxyz=quat_down,
            frame="robot_base",
        )
        res = move_to_pose(grasp_pose, tolerance=0.02, max_steps=350)
        print("move_to_bowl:", res.ok, res.error)

        if res.ok:
            res = close_gripper()
            print("close_gripper:", res.ok, res.error)

            # Lift bowl
            state = get_robot_state()
            curr_p = state.end_effector_poses["primary"].position
            lift_pose = Pose(
                position=(curr_p[0], curr_p[1], curr_p[2] + 0.18),
                quaternion_wxyz=quat_down,
                frame="robot_base",
            )
            res = move_to_pose(lift_pose, tolerance=0.025, max_steps=350)
            print("lift_bowl:", res.ok, res.error)

# 3. Localize bottom drawer
res_drawer = localize_object("open drawer", camera_name="agentview")
if not res_drawer.ok:
    res_drawer = localize_object("bottom drawer", camera_name="agentview")
print("localize drawer:", res_drawer.ok, res_drawer.error)

if res_drawer.ok:
    drw_pts = res_drawer.point_cloud.points
    drw_xs = sorted([float(p[0]) for p in drw_pts])
    drw_ys = sorted([float(p[1]) for p in drw_pts])
    drw_zs = sorted([float(p[2]) for p in drw_pts])
    drw_n = len(drw_pts)

    drw_x = drw_xs[drw_n // 2]
    drw_y = drw_ys[drw_n // 2]
    drw_z_bottom = drw_zs[int(drw_n * 0.2)]
    drw_z_top = drw_zs[int(drw_n * 0.8)]

    state = get_robot_state()
    quat_down = state.end_effector_poses["primary"].quaternion_wxyz

    # Move above drawer
    above_drawer = Pose(
        position=(drw_x, drw_y, drw_z_top + 0.18),
        quaternion_wxyz=quat_down,
        frame="robot_base",
    )
    res = move_to_pose(above_drawer, tolerance=0.03, max_steps=400)
    print("above_drawer:", res.ok, res.error)

    if res.ok:
        # Lower into drawer
        drop_pose = Pose(
            position=(drw_x, drw_y, drw_z_bottom + 0.08),
            quaternion_wxyz=quat_down,
            frame="robot_base",
        )
        res = move_to_pose(drop_pose, tolerance=0.025, max_steps=300)
        print("drop_pose:", res.ok, res.error)

        # Release bowl
        res = open_gripper()
        print("release_bowl:", res.ok, res.error)

        # Lift out of drawer
        state = get_robot_state()
        curr_p = state.end_effector_poses["primary"].position
        lift_out = Pose(
            position=(curr_p[0], curr_p[1], drw_z_top + 0.15),
            quaternion_wxyz=quat_down,
            frame="robot_base",
        )
        res = move_to_pose(lift_out, tolerance=0.03, max_steps=300)
        print("lift_out:", res.ok, res.error)

# 4. Close the drawer
res_cabinet = localize_object("white cabinet", camera_name="agentview")
if not res_cabinet.ok:
    res_cabinet = localize_object("cabinet", camera_name="agentview")
print("localize cabinet:", res_cabinet.ok, res_cabinet.error)

if res_drawer.ok:
    close_gripper()

    drw_pts = res_drawer.point_cloud.points
    drw_xs = sorted([float(p[0]) for p in drw_pts])
    drw_ys = sorted([float(p[1]) for p in drw_pts])
    drw_zs = sorted([float(p[2]) for p in drw_pts])
    drw_n = len(drw_pts)

    drw_x = drw_xs[drw_n // 2]
    drw_min_y = drw_ys[0]
    drw_mid_y = drw_ys[drw_n // 2]
    drw_mid_z = drw_zs[drw_n // 2]

    if res_cabinet.ok:
        cab_pts = res_cabinet.point_cloud.points
        cab_ys_vals = sorted([float(p[1]) for p in cab_pts])
        cab_target_y = cab_ys_vals[len(cab_ys_vals) // 2]
    else:
        cab_target_y = drw_mid_y + 0.20

    state = get_robot_state()
    quat_down = state.end_effector_poses["primary"].quaternion_wxyz

    start_push_y = min(drw_min_y - 0.05, drw_mid_y - 0.12)

    pre_push = Pose(
        position=(drw_x, start_push_y, drw_mid_z + 0.15),
        quaternion_wxyz=quat_down,
        frame="robot_base",
    )
    res = move_to_pose(pre_push, tolerance=0.03, max_steps=400)
    print("pre_push:", res.ok, res.error)

    if res.ok:
        down_push = Pose(
            position=(drw_x, start_push_y, drw_mid_z),
            quaternion_wxyz=quat_down,
            frame="robot_base",
        )
        res = move_to_pose(down_push, tolerance=0.025, max_steps=300)
        print("down_push:", res.ok, res.error)

        push_goal = Pose(
            position=(drw_x, cab_target_y, drw_mid_z),
            quaternion_wxyz=quat_down,
            frame="robot_base",
        )
        res = move_to_pose(push_goal, tolerance=0.03, max_steps=450)
        print("push_close:", res.ok, res.error)
