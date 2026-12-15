import math

# Step 1: Open gripper
res_open = open_gripper()
print("open_gripper:", res_open.ok, res_open.error)

# Step 2: Localize the wine bottle
loc_bottle = localize_object("wine bottle", camera_name="agentview")
print("localize_bottle:", loc_bottle.ok, loc_bottle.error)

bottle_bottom_offset = 0.10

if loc_bottle.ok:
    pts = loc_bottle.point_cloud.points
    xs = sorted([float(p[0]) for p in pts])
    ys = sorted([float(p[1]) for p in pts])
    zs = sorted([float(p[2]) for p in pts])
    n = len(pts)

    gx = xs[n // 2]
    gy = ys[n // 2]
    # Grasp near upper portion of the wine bottle
    gz = zs[int(n * 0.75)]
    bottle_min_z = zs[0]
    bottle_bottom_offset = gz - bottle_min_z

    state = get_robot_state()
    downward = state.end_effector_poses["primary"].quaternion_wxyz

    # Pre-grasp approach
    pre_grasp = Pose(
        position=(gx, gy, gz + 0.18),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res_pre = move_to_pose(pre_grasp, tolerance=0.03, max_steps=400)
    print("move_pregrasp:", res_pre.ok, res_pre.error)

    if res_pre.ok:
        grasp_pose = Pose(
            position=(gx, gy, gz),
            quaternion_wxyz=downward,
            frame="robot_base",
        )
        res_grasp = move_to_pose(grasp_pose, tolerance=0.02, max_steps=350)
        print("move_grasp:", res_grasp.ok, res_grasp.error)

        if res_grasp.ok:
            res_close = close_gripper()
            print("close_gripper:", res_close.ok, res_close.error)

            # Lift the bottle in short steps
            for i in range(3):
                st = get_robot_state()
                cur_pose = st.end_effector_poses["primary"]
                lift_p = Pose(
                    position=(
                        cur_pose.position[0],
                        cur_pose.position[1],
                        cur_pose.position[2] + 0.08,
                    ),
                    quaternion_wxyz=cur_pose.quaternion_wxyz,
                    frame="robot_base",
                )
                res_lift = move_to_pose(lift_p, tolerance=0.02, max_steps=200)
                print("lift_step:", res_lift.ok, res_lift.error)
                if not res_lift.ok:
                    break

# Step 3: Localize the drawer
loc_drawer = localize_object("top of the drawer", camera_name="agentview")
if not loc_drawer.ok:
    loc_drawer = localize_object("drawer", camera_name="agentview")
print("localize_drawer:", loc_drawer.ok, loc_drawer.error)

if loc_drawer.ok:
    pts_d = loc_drawer.point_cloud.points
    dxs = sorted([float(p[0]) for p in pts_d])
    dys = sorted([float(p[1]) for p in pts_d])
    dzs = sorted([float(p[2]) for p in pts_d])
    nd = len(pts_d)

    dx = dxs[nd // 2]
    dy = dys[nd // 2]
    top_z = dzs[int(nd * 0.95)]

    st = get_robot_state()
    cur_quat = st.end_effector_poses["primary"].quaternion_wxyz

    place_z = top_z + bottle_bottom_offset + 0.05

    # Move above target
    above_pose = Pose(
        position=(dx, dy, place_z + 0.15),
        quaternion_wxyz=cur_quat,
        frame="robot_base",
    )
    res_above = move_to_pose(above_pose, tolerance=0.03, max_steps=400)
    print("move_above_drawer:", res_above.ok, res_above.error)

    if res_above.ok:
        place_pose = Pose(
            position=(dx, dy, place_z),
            quaternion_wxyz=cur_quat,
            frame="robot_base",
        )
        res_place = move_to_pose(place_pose, tolerance=0.025, max_steps=350)
        print("move_place:", res_place.ok, res_place.error)

        res_release = open_gripper()
        print("open_gripper_placed:", res_release.ok, res_release.error)

        # Retreat upward
        st = get_robot_state()
        cur_pose = st.end_effector_poses["primary"]
        retreat_p = Pose(
            position=(
                cur_pose.position[0],
                cur_pose.position[1],
                cur_pose.position[2] + 0.15,
            ),
            quaternion_wxyz=cur_pose.quaternion_wxyz,
            frame="robot_base",
        )
        res_retreat = move_to_pose(retreat_p, tolerance=0.03, max_steps=300)
        print("move_retreat:", res_retreat.ok, res_retreat.error)
