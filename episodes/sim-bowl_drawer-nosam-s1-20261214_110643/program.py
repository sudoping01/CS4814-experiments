import math

# Open gripper initially
res = open_gripper()
print("open_gripper:", res.ok)

# Localize black bowl
bowl_res = localize_object("black bowl", camera_name="agentview")
if not bowl_res.ok:
    bowl_res = localize_object("bowl", camera_name="agentview")
print("localize_bowl:", bowl_res.ok)

if bowl_res.ok:
    pts = bowl_res.point_cloud.points
    xs = sorted([float(p[0]) for p in pts])
    ys = sorted([float(p[1]) for p in pts])
    zs = sorted([float(p[2]) for p in pts])
    n = len(pts)
    b_x = xs[n // 2]
    b_y = ys[n // 2]
    b_z = zs[int(n * 0.75)] - 0.02

    state = get_robot_state()
    downward = state.end_effector_poses["primary"].quaternion_wxyz

    # Pre-grasp position above bowl
    pre_grasp = Pose(
        position=(b_x, b_y, b_z + 0.15),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res = move_to_pose(pre_grasp, tolerance=0.025, max_steps=350)
    print("pre_grasp:", res.ok)

    # Move down to grasp
    grasp_pose = Pose(
        position=(b_x, b_y, b_z),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res = move_to_pose(grasp_pose, tolerance=0.02, max_steps=300)
    print("move_to_grasp:", res.ok)

    # Close gripper to pick up bowl
    res = close_gripper()
    print("close_gripper:", res.ok)

    # Lift bowl incrementally
    for i in range(3):
        st = get_robot_state().end_effector_poses["primary"]
        lift_p = Pose(
            position=(st.position[0], st.position[1], st.position[2] + 0.05),
            quaternion_wxyz=st.quaternion_wxyz,
            frame="robot_base",
        )
        res = move_to_pose(lift_p, tolerance=0.02, max_steps=200)
        print("lift_step:", res.ok)

    # Localize bottom open drawer
    drawer_res = localize_object("bottom drawer", camera_name="agentview")
    if not drawer_res.ok:
        drawer_res = localize_object("drawer", camera_name="agentview")
    print("localize_drawer:", drawer_res.ok)

    if drawer_res.ok:
        d_pts = drawer_res.point_cloud.points
        d_xs = sorted([float(p[0]) for p in d_pts])
        d_ys = sorted([float(p[1]) for p in d_pts])
        d_zs = sorted([float(p[2]) for p in d_pts])
        dn = len(d_pts)
        d_x = d_xs[dn // 2]
        d_y = d_ys[dn // 2]
        d_z_top = d_zs[-1]
        d_z_bot = d_zs[0]

        # Move above drawer cavity
        above_drawer = Pose(
            position=(d_x, d_y, d_z_top + 0.15),
            quaternion_wxyz=downward,
            frame="robot_base",
        )
        res = move_to_pose(above_drawer, tolerance=0.025, max_steps=350)
        print("above_drawer:", res.ok)

        # Lower into bottom drawer
        in_drawer = Pose(
            position=(d_x, d_y, d_z_bot + 0.08),
            quaternion_wxyz=downward,
            frame="robot_base",
        )
        res = move_to_pose(in_drawer, tolerance=0.02, max_steps=300)
        print("in_drawer:", res.ok)

        # Open gripper to place bowl inside
        res = open_gripper()
        print("open_gripper_release:", res.ok)

        # Lift end effector out of drawer
        st = get_robot_state().end_effector_poses["primary"]
        retreat = Pose(
            position=(st.position[0], st.position[1], st.position[2] + 0.15),
            quaternion_wxyz=downward,
            frame="robot_base",
        )
        res = move_to_pose(retreat, tolerance=0.025, max_steps=300)
        print("retreat:", res.ok)

    # Close gripper to form a solid end-effector for pushing drawer shut
    res = close_gripper()
    print("close_gripper_push:", res.ok)

    # Localize cabinet body and bottom drawer handle to compute push direction
    cab_res = localize_object("cabinet", camera_name="agentview")
    handle_res = localize_object(
        "bottom drawer handle", camera_name="agentview"
    )
    if not handle_res.ok:
        handle_res = localize_object("drawer handle", camera_name="agentview")
    if not handle_res.ok:
        handle_res = localize_object("drawer", camera_name="agentview")
    print("localize_handle:", handle_res.ok)

    if cab_res.ok and handle_res.ok:
        c_pts = cab_res.point_cloud.points
        c_x = sum(float(p[0]) for p in c_pts) / len(c_pts)
        c_y = sum(float(p[1]) for p in c_pts) / len(c_pts)

        h_pts = handle_res.point_cloud.points
        h_x = sum(float(p[0]) for p in h_pts) / len(h_pts)
        h_y = sum(float(p[1]) for p in h_pts) / len(h_pts)
        h_zs = sorted([float(p[2]) for p in h_pts])
        h_z = h_zs[len(h_zs) // 2]

        dx = c_x - h_x
        dy = c_y - h_y
        dist = math.sqrt(dx * dx + dy * dy)
        if dist > 0.001:
            ux = dx / dist
            uy = dy / dist
        else:
            ux, uy = 0.0, -1.0

        # Position gripper behind drawer handle
        pre_push = Pose(
            position=(h_x - 0.12 * ux, h_y - 0.12 * uy, h_z + 0.02),
            quaternion_wxyz=downward,
            frame="robot_base",
        )
        res = move_to_pose(pre_push, tolerance=0.025, max_steps=350)
        print("pre_push:", res.ok)

        # Contact handle
        contact = Pose(
            position=(h_x - 0.02 * ux, h_y - 0.02 * uy, h_z + 0.02),
            quaternion_wxyz=downward,
            frame="robot_base",
        )
        res = move_to_pose(contact, tolerance=0.02, max_steps=300)
        print("contact_push:", res.ok)

        # Push drawer straight back into cabinet
        push_dist = min(dist * 0.85, 0.25)
        push_end = Pose(
            position=(h_x + push_dist * ux, h_y + push_dist * uy, h_z + 0.02),
            quaternion_wxyz=downward,
            frame="robot_base",
        )
        res = move_to_pose(push_end, tolerance=0.03, max_steps=400)
        print("push_drawer_closed:", res.ok)
