# Open gripper
res_open = open_gripper()
print("open_gripper:", res_open.ok, res_open.error)

# Localize the wine bottle
bottle = localize_object("wine bottle", camera_name="agentview")
if not bottle.ok:
    bottle = localize_object("black bottle", camera_name="agentview")
print("localize_bottle:", bottle.ok, bottle.error)

if bottle.ok:
    pts = bottle.point_cloud.points
    xs = sorted([p[0] for p in pts])
    ys = sorted([p[1] for p in pts])
    zs = sorted([p[2] for p in pts])
    center_x = xs[len(xs) // 2]
    center_y = ys[len(ys) // 2]
    max_z = zs[-1]
    min_z = zs[0]
    grasp_z = max_z - 0.05

    downward = get_robot_state().end_effector_poses["primary"].quaternion_wxyz

    # Approach from above
    pregrasp_pose = Pose(
        position=(center_x, center_y, max_z + 0.18),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res_pregrasp = move_to_pose(pregrasp_pose, tolerance=0.03, max_steps=400)
    print("move_to_pregrasp:", res_pregrasp.ok, res_pregrasp.error)

    # Move down to grasp
    grasp_pose = Pose(
        position=(center_x, center_y, grasp_z),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res_grasp = move_to_pose(grasp_pose, tolerance=0.02, max_steps=350)
    print("move_to_grasp:", res_grasp.ok, res_grasp.error)

    # Close gripper
    res_close = close_gripper()
    print("close_gripper:", res_close.ok, res_close.error)

    # Lift object safely
    for step in range(4):
        st = get_robot_state()
        p = st.end_effector_poses["primary"]
        lift_p = Pose(
            position=(p.position[0], p.position[1], p.position[2] + 0.06),
            quaternion_wxyz=p.quaternion_wxyz,
            frame=p.frame,
        )
        res_lift = move_to_pose(lift_p, tolerance=0.02, max_steps=200)
        print("lift_step:", step, res_lift.ok, res_lift.error)
        if not res_lift.ok:
            break

    # Localize drawer / cabinet
    drawer = localize_object("drawer", camera_name="agentview")
    if not drawer.ok:
        drawer = localize_object("wooden cabinet", camera_name="agentview")
    print("localize_drawer:", drawer.ok, drawer.error)

    if drawer.ok:
        d_pts = drawer.point_cloud.points
        d_xs = sorted([p[0] for p in d_pts])
        d_ys = sorted([p[1] for p in d_pts])
        d_zs = sorted([p[2] for p in d_pts])
        d_center_x = d_xs[len(d_xs) // 2]
        d_center_y = d_ys[len(d_ys) // 2]
        d_top_z = d_zs[-1]

        # Calculate height so bottle bottom clears top of drawer
        bottle_length = grasp_z - min_z
        place_z = d_top_z + bottle_length + 0.04

        # Move above target
        above_pose = Pose(
            position=(d_center_x, d_center_y, d_top_z + 0.25),
            quaternion_wxyz=downward,
            frame="robot_base",
        )
        res_above = move_to_pose(above_pose, tolerance=0.03, max_steps=400)
        print("move_above_drawer:", res_above.ok, res_above.error)

        # Move to placement pose
        place_pose = Pose(
            position=(d_center_x, d_center_y, place_z),
            quaternion_wxyz=downward,
            frame="robot_base",
        )
        res_place = move_to_pose(place_pose, tolerance=0.025, max_steps=350)
        print("move_to_place:", res_place.ok, res_place.error)

        # Release
        res_rel = open_gripper()
        print("open_gripper_release:", res_rel.ok, res_rel.error)

        # Retreat upward
        st = get_robot_state()
        p = st.end_effector_poses["primary"]
        retreat_p = Pose(
            position=(p.position[0], p.position[1], p.position[2] + 0.15),
            quaternion_wxyz=p.quaternion_wxyz,
            frame=p.frame,
        )
        res_retreat = move_to_pose(retreat_p, tolerance=0.03, max_steps=300)
        print("retreat:", res_retreat.ok, res_retreat.error)
