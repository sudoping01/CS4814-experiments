# Close the microwave door by pushing it shut along an arc path.

close_res = close_gripper()
print("close_gripper:", close_res.ok, close_res.error)

loc = localize_object("microwave door", camera_name="agentview")
print("localize door:", loc.ok)

if not loc.ok:
    loc = localize_object("microwave", camera_name="agentview")
    print("localize microwave:", loc.ok)

if loc.ok:
    pts = loc.point_cloud.points
    xs = [float(p[0]) for p in pts]
    ys = [float(p[1]) for p in pts]
    zs = [float(p[2]) for p in pts]

    x_min, x_max = min(xs), max(xs)
    y_min, y_max = min(ys), max(ys)
    z_min, z_max = min(zs), max(zs)

    L = max(x_max - x_min, 0.15)
    z_mid = (z_min + z_max) / 2.0

    state = get_robot_state()
    quat = state.end_effector_poses["primary"].quaternion_wxyz

    # Approach above outer edge of the open door
    p_above = Pose(
        position=(x_max + 0.05, y_max + 0.08, z_mid + 0.15),
        quaternion_wxyz=quat,
        frame="robot_base",
    )
    res = move_to_pose(p_above, tolerance=0.03, max_steps=400)
    print("approach_above:", res.ok, res.error)

    # Lower to push height
    p_height = Pose(
        position=(x_max + 0.05, y_max + 0.08, z_mid),
        quaternion_wxyz=quat,
        frame="robot_base",
    )
    res = move_to_pose(p_height, tolerance=0.03, max_steps=300)
    print("approach_height:", res.ok, res.error)

    # Arc sequence to swing door shut
    targets = [
        (x_min + 0.7 * L, y_max - 0.2 * L, z_mid),
        (x_min + 0.4 * L, y_min - 0.4 * L, z_mid),
        (x_min + 0.1 * L, y_min - 0.7 * L, z_mid),
        (x_min - 0.02, y_min - 0.7 * L, z_mid),
    ]

    for idx, (px, py, pz) in enumerate(targets):
        p_push = Pose(
            position=(px, py, pz),
            quaternion_wxyz=quat,
            frame="robot_base",
        )
        res = move_to_pose(p_push, tolerance=0.03, max_steps=300)
        print("push_step_" + str(idx) + ":", res.ok, res.error)
