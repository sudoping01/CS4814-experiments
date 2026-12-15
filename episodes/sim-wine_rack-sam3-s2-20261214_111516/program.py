# Open gripper before approaching object
res = open_gripper()
print("open:", res.ok)

# Localize the wine bottle
bottle = localize_object("wine bottle", camera_name="agentview")
if not bottle.ok:
    bottle = localize_object("black bottle", camera_name="agentview")
print("localize bottle:", bottle.ok)

if bottle.ok:
    pts = bottle.point_cloud.points
    xs = sorted([float(p[0]) for p in pts])
    ys = sorted([float(p[1]) for p in pts])
    zs = sorted([float(p[2]) for p in pts])

    center_x = sum(xs) / len(xs)
    center_y = sum(ys) / len(ys)
    max_z = zs[-1]

    state = get_robot_state()
    downward = state.end_effector_poses["primary"].quaternion_wxyz

    # Move to pre-grasp above bottle
    pregrasp = Pose(
        position=(center_x, center_y, max_z + 0.15),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res = move_to_pose(pregrasp, tolerance=0.025, max_steps=400)
    print("pregrasp:", res.ok)

    # Lower to grasp upper part of bottle neck
    grasp = Pose(
        position=(center_x, center_y, max_z - 0.06),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res = move_to_pose(grasp, tolerance=0.02, max_steps=350)
    print("grasp move:", res.ok)

    # Close gripper to hold bottle
    res = close_gripper()
    print("close:", res.ok)

    # Lift bottle up
    lift = Pose(
        position=(center_x, center_y, max_z + 0.20),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res = move_to_pose(lift, tolerance=0.025, max_steps=350)
    print("lift:", res.ok)

    # Localize the wooden rack
    rack = localize_object("wooden rack", camera_name="agentview")
    if not rack.ok:
        rack = localize_object("rack", camera_name="agentview")
    print("localize rack:", rack.ok)

    if rack.ok:
        r_pts = rack.point_cloud.points
        r_xs = sorted([float(p[0]) for p in r_pts])
        r_ys = sorted([float(p[1]) for p in r_pts])
        r_zs = sorted([float(p[2]) for p in r_pts])

        r_x = sum(r_xs) / len(r_xs)
        r_y = sum(r_ys) / len(r_ys)
        r_max_z = r_zs[-1]

        # Move high above rack
        above_rack = Pose(
            position=(r_x, r_y, r_max_z + 0.25),
            quaternion_wxyz=downward,
            frame="robot_base",
        )
        res = move_to_pose(above_rack, tolerance=0.03, max_steps=400)
        print("above rack:", res.ok)

        # Lower to place on rack surface
        place = Pose(
            position=(r_x, r_y, r_max_z + 0.12),
            quaternion_wxyz=downward,
            frame="robot_base",
        )
        res = move_to_pose(place, tolerance=0.025, max_steps=350)
        print("place:", res.ok)

        # Release bottle
        res = open_gripper()
        print("release:", res.ok)

        # Retreat upward
        retreat = Pose(
            position=(r_x, r_y, r_max_z + 0.30),
            quaternion_wxyz=downward,
            frame="robot_base",
        )
        res = move_to_pose(retreat, tolerance=0.03, max_steps=300)
        print("retreat:", res.ok)
