# Open gripper at start
res = open_gripper()
print("open_gripper:", res.ok, res.error)

# Localize wine bottle
bottle_res = localize_object("wine bottle", camera_name="agentview")
if not bottle_res.ok:
    bottle_res = localize_object("black bottle", camera_name="agentview")
print("localize bottle:", bottle_res.ok, bottle_res.error)

if bottle_res.ok:
    pts = bottle_res.point_cloud.points
    xs = sorted([float(p[0]) for p in pts])
    ys = sorted([float(p[1]) for p in pts])
    zs = sorted([float(p[2]) for p in pts])
    
    grasp_x = (xs[0] + xs[-1]) / 2.0
    grasp_y = (ys[0] + ys[-1]) / 2.0
    bottle_top = zs[-1]
    bottle_bottom = zs[0]
    grasp_z = bottle_top - 0.05
    bottle_bottom_offset = grasp_z - bottle_bottom

    state = get_robot_state()
    quat = state.end_effector_poses["primary"].quaternion_wxyz

    # Approach from above
    pregrasp_pose = Pose(
        position=(grasp_x, grasp_y, grasp_z + 0.15),
        quaternion_wxyz=quat,
        frame="robot_base"
    )
    res = move_to_pose(pregrasp_pose, tolerance=0.025, max_steps=400)
    print("move_to_pregrasp:", res.ok, res.error)

    # Descend to grasp bottle
    grasp_pose = Pose(
        position=(grasp_x, grasp_y, grasp_z),
        quaternion_wxyz=quat,
        frame="robot_base"
    )
    res = move_to_pose(grasp_pose, tolerance=0.02, max_steps=350)
    print("move_to_grasp:", res.ok, res.error)

    # Close gripper
    res_close = close_gripper()
    print("close_gripper:", res_close.ok, res_close.error)

    # Lift bottle
    for step_idx in range(4):
        st = get_robot_state()
        cur_p = st.end_effector_poses["primary"].position
        lift_pose = Pose(
            position=(cur_p[0], cur_p[1], cur_p[2] + 0.06),
            quaternion_wxyz=quat,
            frame="robot_base"
        )
        res = move_to_pose(lift_pose, tolerance=0.02, max_steps=200)
        print("lift_step:", res.ok, res.error)
        if not res.ok:
            break

    # Localize rack
    rack_res = localize_object("wooden rack", camera_name="agentview")
    if not rack_res.ok:
        rack_res = localize_object("rack", camera_name="agentview")
    print("localize rack:", rack_res.ok, rack_res.error)

    if rack_res.ok:
        r_pts = rack_res.point_cloud.points
        r_xs = sorted([float(p[0]) for p in r_pts])
        r_ys = sorted([float(p[1]) for p in r_pts])
        r_zs = sorted([float(p[2]) for p in r_pts])
        
        rack_center_x = (r_xs[0] + r_xs[-1]) / 2.0
        rack_center_y = (r_ys[0] + r_ys[-1]) / 2.0
        rack_top_z = r_zs[-1]

        # Position above rack top
        above_z = rack_top_z + bottle_bottom_offset + 0.15
        above_pose = Pose(
            position=(rack_center_x, rack_center_y, above_z),
            quaternion_wxyz=quat,
            frame="robot_base"
        )
        res = move_to_pose(above_pose, tolerance=0.03, max_steps=450)
        print("move_above_rack:", res.ok, res.error)

        # Place onto rack top
        place_z = rack_top_z + bottle_bottom_offset + 0.03
        place_pose = Pose(
            position=(rack_center_x, rack_center_y, place_z),
            quaternion_wxyz=quat,
            frame="robot_base"
        )
        res = move_to_pose(place_pose, tolerance=0.025, max_steps=350)
        print("move_to_place:", res.ok, res.error)

        # Release bottle
        res_open = open_gripper()
        print("open_gripper_release:", res_open.ok, res_open.error)

        # Retreat upward
        st = get_robot_state()
        cur_p = st.end_effector_poses["primary"].position
        retreat_pose = Pose(
            position=(cur_p[0], cur_p[1], cur_p[2] + 0.15),
            quaternion_wxyz=quat,
            frame="robot_base"
        )
        res = move_to_pose(retreat_pose, tolerance=0.03, max_steps=250)
        print("retreat:", res.ok, res.error)
