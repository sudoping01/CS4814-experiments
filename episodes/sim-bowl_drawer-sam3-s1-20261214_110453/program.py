import math

# Step 1: Open gripper
res = open_gripper()
print("open_gripper:", res.ok, res.error)

# Step 2: Localize black bowl
bowl = localize_object("black bowl", camera_name="agentview")
if not bowl.ok:
    bowl = localize_object("bowl", camera_name="agentview")
print("localize bowl:", bowl.ok, bowl.error)

if bowl.ok:
    pts = bowl.point_cloud.points
    xs = sorted([float(p[0]) for p in pts])
    ys = sorted([float(p[1]) for p in pts])
    zs = sorted([float(p[2]) for p in pts])
    n = len(pts)

    bowl_x = xs[n // 2]
    bowl_y = ys[n // 2]
    bowl_top_z = zs[int(n * 0.9)] - 0.02

    state = get_robot_state()
    downward = state.end_effector_poses["primary"].quaternion_wxyz

    # Approach from above
    pre_grasp = Pose(
        position=(bowl_x, bowl_y, bowl_top_z + 0.15),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res = move_to_pose(pre_grasp, tolerance=0.025, max_steps=400)
    print("pre_grasp bowl:", res.ok, res.error)

    grasp_pose = Pose(
        position=(bowl_x, bowl_y, bowl_top_z),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res = move_to_pose(grasp_pose, tolerance=0.02, max_steps=350)
    print("grasp bowl:", res.ok, res.error)

    res = close_gripper()
    print("close gripper:", res.ok, res.error)

    # Lift bowl clear of table
    for i in range(3):
        st = get_robot_state()
        cur_p = st.end_effector_poses["primary"].position
        lift_p = Pose(
            position=(cur_p[0], cur_p[1], cur_p[2] + 0.06),
            quaternion_wxyz=downward,
            frame="robot_base",
        )
        res = move_to_pose(lift_p, tolerance=0.02, max_steps=200)
        print(f"lift bowl step {i}:", res.ok, res.error)

# Step 3: Localize open drawer
drawer = localize_object("open drawer", camera_name="agentview")
if not drawer.ok:
    drawer = localize_object("bottom drawer", camera_name="agentview")
print("localize drawer:", drawer.ok, drawer.error)

if drawer.ok:
    d_pts = drawer.point_cloud.points
    d_xs = sorted([float(p[0]) for p in d_pts])
    d_ys = sorted([float(p[1]) for p in d_pts])
    d_zs = sorted([float(p[2]) for p in d_pts])
    dn = len(d_pts)

    drawer_x = d_xs[dn // 2]
    drawer_y = d_ys[dn // 2]
    drawer_z_top = d_zs[int(dn * 0.8)]
    drawer_z_inside = d_zs[int(dn * 0.3)] + 0.08

    state = get_robot_state()
    downward = state.end_effector_poses["primary"].quaternion_wxyz

    # Move high above drawer
    above = Pose(
        position=(drawer_x, drawer_y, drawer_z_top + 0.20),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res = move_to_pose(above, tolerance=0.03, max_steps=400)
    print("above drawer:", res.ok, res.error)

    # Lower inside drawer box
    inside = Pose(
        position=(drawer_x, drawer_y, drawer_z_inside),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res = move_to_pose(inside, tolerance=0.02, max_steps=350)
    print("inside drawer:", res.ok, res.error)

    res = open_gripper()
    print("release bowl:", res.ok, res.error)

    # Lift out of drawer
    st = get_robot_state()
    cur_p = st.end_effector_poses["primary"].position
    lift_out = Pose(
        position=(cur_p[0], cur_p[1], cur_p[2] + 0.20),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res = move_to_pose(lift_out, tolerance=0.03, max_steps=300)
    print("lift out of drawer:", res.ok, res.error)

# Step 4: Close drawer by pushing handle
res = close_gripper()
print("close gripper for push:", res.ok, res.error)

handle = localize_object("drawer handle", camera_name="agentview")
if not handle.ok:
    handle = localize_object("open drawer", camera_name="agentview")
print("localize handle:", handle.ok, handle.error)

if handle.ok:
    h_pts = handle.point_cloud.points
    h_xs = sorted([float(p[0]) for p in h_pts])
    h_ys = sorted([float(p[1]) for p in h_pts])
    h_zs = sorted([float(p[2]) for p in h_pts])
    hn = len(h_pts)

    push_x = h_xs[hn // 2]
    push_z = h_zs[hn // 2]
    min_y = h_ys[0]

    state = get_robot_state()
    downward = state.end_effector_poses["primary"].quaternion_wxyz

    # Position pusher outside drawer
    push_pre = Pose(
        position=(push_x, min_y - 0.08, push_z),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res = move_to_pose(push_pre, tolerance=0.03, max_steps=350)
    print("push pre-pose:", res.ok, res.error)

    # Push drawer back into cabinet (+y direction)
    push_post = Pose(
        position=(push_x, min_y + 0.25, push_z),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res = move_to_pose(push_post, tolerance=0.03, max_steps=400)
    print("push drawer closed:", res.ok, res.error)
