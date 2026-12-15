# Open gripper
res_open = open_gripper()
print("open_gripper:", res_open.ok, res_open.error)

# Localize the wine bottle
bottle = localize_object("wine bottle", camera_name="agentview")
if not bottle.ok:
    bottle = localize_object("bottle", camera_name="agentview")
print("localize bottle:", bottle.ok, bottle.error)

if bottle.ok:
    pts = bottle.point_cloud.points
    xs = sorted([p[0] for p in pts])
    ys = sorted([p[1] for p in pts])
    zs = sorted([p[2] for p in pts])
    n = len(pts)

    bx = xs[n // 2]
    by = ys[n // 2]
    bz = zs[-1] - 0.05

    state = get_robot_state()
    q_down = state.end_effector_poses["primary"].quaternion_wxyz

    # Approach from above
    pregrasp_pose = Pose(
        position=(bx, by, bz + 0.15),
        quaternion_wxyz=q_down,
        frame="robot_base",
    )
    res_pre = move_to_pose(pregrasp_pose, tolerance=0.03, max_steps=400)
    print("move_to_pregrasp:", res_pre.ok, res_pre.error)

    # Move to grasp position
    grasp_pose = Pose(
        position=(bx, by, bz),
        quaternion_wxyz=q_down,
        frame="robot_base",
    )
    res_grasp = move_to_pose(grasp_pose, tolerance=0.02, max_steps=350)
    print("move_to_grasp:", res_grasp.ok, res_grasp.error)

    # Grasp bottle
    res_close = close_gripper()
    print("close_gripper:", res_close.ok, res_close.error)

    # Lift bottle
    lift_pose = Pose(
        position=(bx, by, bz + 0.25),
        quaternion_wxyz=q_down,
        frame="robot_base",
    )
    res_lift = move_to_pose(lift_pose, tolerance=0.03, max_steps=350)
    print("lift:", res_lift.ok, res_lift.error)

    # Localize the drawer
    drawer = localize_object("drawer", camera_name="agentview")
    if not drawer.ok:
        drawer = localize_object("black drawer", camera_name="agentview")
    print("localize drawer:", drawer.ok, drawer.error)

    if drawer.ok:
        d_pts = drawer.point_cloud.points
        d_zs = sorted([p[2] for p in d_pts])
        d_top_z = d_zs[-1]

        top_pts = [p for p in d_pts if p[2] > d_top_z - 0.05]
        if len(top_pts) > 0:
            dx = sum([p[0] for p in top_pts]) / len(top_pts)
            dy = sum([p[1] for p in top_pts]) / len(top_pts)
        else:
            dx = drawer.geometry.pose.position[0]
            dy = drawer.geometry.pose.position[1]

        # Move above drawer top
        above_drawer = Pose(
            position=(dx, dy, d_top_z + 0.30),
            quaternion_wxyz=q_down,
            frame="robot_base",
        )
        res_above = move_to_pose(above_drawer, tolerance=0.03, max_steps=400)
        print("move_above_drawer:", res_above.ok, res_above.error)

        # Lower bottle onto top of drawer
        place_pose = Pose(
            position=(dx, dy, d_top_z + 0.20),
            quaternion_wxyz=q_down,
            frame="robot_base",
        )
        res_place = move_to_pose(place_pose, tolerance=0.02, max_steps=350)
        print("move_to_place:", res_place.ok, res_place.error)

        # Release bottle
        res_rel = open_gripper()
        print("open_gripper:", res_rel.ok, res_rel.error)

        # Retreat upwards
        retreat_pose = Pose(
            position=(dx, dy, d_top_z + 0.35),
            quaternion_wxyz=q_down,
            frame="robot_base",
        )
        res_ret = move_to_pose(retreat_pose, tolerance=0.03, max_steps=350)
        print("retreat:", res_ret.ok, res_ret.error)
