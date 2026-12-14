# Open gripper before approaching target object
res_open = open_gripper()
print("open gripper:", res_open.ok, res_open.error)

# Localize the wine bottle
bottle_loc = localize_object("wine bottle", camera_name="agentview")
if not bottle_loc.ok:
    bottle_loc = localize_object("black bottle", camera_name="agentview")
print("localize bottle:", bottle_loc.ok, bottle_loc.error)

if bottle_loc.ok:
    points = bottle_loc.point_cloud.points
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    zs = [p[2] for p in points]

    b_x = sum(xs) / len(xs)
    b_y = sum(ys) / len(ys)
    z_max = max(zs)
    b_z = z_max - 0.05

    state = get_robot_state()
    downward = state.end_effector_poses["primary"].quaternion_wxyz

    # Pre-grasp pose
    pregrasp_pose = Pose(
        position=(b_x, b_y, b_z + 0.18),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res = move_to_pose(pregrasp_pose, tolerance=0.03, max_steps=400)
    print("pregrasp:", res.ok, res.error)

    # Grasp pose
    grasp_pose = Pose(
        position=(b_x, b_y, b_z),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res = move_to_pose(grasp_pose, tolerance=0.02, max_steps=350)
    print("grasp position:", res.ok, res.error)

    # Close gripper
    res_close = close_gripper()
    print("close gripper:", res_close.ok, res_close.error)

    # Lift object safely in steps
    for i in range(4):
        curr_pose = get_robot_state().end_effector_poses["primary"]
        lift_pose = Pose(
            position=(curr_pose.position[0], curr_pose.position[1], curr_pose.position[2] + 0.05),
            quaternion_wxyz=curr_pose.quaternion_wxyz,
            frame="robot_base",
        )
        res_lift = move_to_pose(lift_pose, tolerance=0.02, max_steps=200)
        print(f"lift step {i+1}:", res_lift.ok, res_lift.error)
        if not res_lift.ok:
            break

    # Localize the rack
    rack_loc = localize_object("wooden rack", camera_name="agentview")
    if not rack_loc.ok:
        rack_loc = localize_object("rack", camera_name="agentview")
    print("localize rack:", rack_loc.ok, rack_loc.error)

    if rack_loc.ok:
        rack_pts = rack_loc.point_cloud.points
        r_xs = [p[0] for p in rack_pts]
        r_ys = [p[1] for p in rack_pts]
        r_zs = [p[2] for p in rack_pts]

        r_x = sum(r_xs) / len(r_xs)
        r_y = sum(r_ys) / len(r_ys)
        r_z_max = max(r_zs)

        curr_pose = get_robot_state().end_effector_poses["primary"]

        # Move above rack target
        above_rack = Pose(
            position=(r_x, r_y, max(curr_pose.position[2], r_z_max + 0.22)),
            quaternion_wxyz=downward,
            frame="robot_base",
        )
        res = move_to_pose(above_rack, tolerance=0.03, max_steps=400)
        print("move above rack:", res.ok, res.error)

        # Lower onto rack surface
        place_pose = Pose(
            position=(r_x, r_y, r_z_max + 0.10),
            quaternion_wxyz=downward,
            frame="robot_base",
        )
        res = move_to_pose(place_pose, tolerance=0.03, max_steps=350)
        print("move to place:", res.ok, res.error)

        # Release gripper
        res_rel = open_gripper()
        print("release bottle:", res_rel.ok, res_rel.error)

        # Retreat upward
        curr_pose = get_robot_state().end_effector_poses["primary"]
        retreat_pose = Pose(
            position=(curr_pose.position[0], curr_pose.position[1], curr_pose.position[2] + 0.15),
            quaternion_wxyz=curr_pose.quaternion_wxyz,
            frame="robot_base",
        )
        res_ret = move_to_pose(retreat_pose, tolerance=0.03, max_steps=300)
        print("retreat:", res_ret.ok, res_ret.error)
