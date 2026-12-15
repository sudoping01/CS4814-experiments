import math

# Step 1: Open gripper
res = open_gripper()
print("open_gripper:", res.ok, res.error)

# Step 2: Localize black bowl
bowl_res = localize_object("black bowl", camera_name="agentview")
if not bowl_res.ok:
    bowl_res = localize_object("bowl", camera_name="agentview")
print("localize_bowl:", bowl_res.ok, bowl_res.error)

if bowl_res.ok:
    pts = bowl_res.point_cloud.points
    xs = sorted([p[0] for p in pts])
    ys = sorted([p[1] for p in pts])
    zs = sorted([p[2] for p in pts])
    n = len(pts)
    bx = xs[n // 2]
    by = ys[n // 2]
    bz_top = zs[int(n * 0.9)]
    grasp_z = bz_top - 0.02

    state = get_robot_state()
    downward = state.end_effector_poses["primary"].quaternion_wxyz

    # Pregrasp
    pregrasp = Pose(position=(bx, by, bz_top + 0.15), quaternion_wxyz=downward, frame="robot_base")
    res = move_to_pose(pregrasp, tolerance=0.03, max_steps=400)
    print("pregrasp_bowl:", res.ok, res.error)

    # Grasp
    grasp_pose = Pose(position=(bx, by, grasp_z), quaternion_wxyz=downward, frame="robot_base")
    res = move_to_pose(grasp_pose, tolerance=0.02, max_steps=350)
    print("grasp_bowl:", res.ok, res.error)

    # Close gripper
    res = close_gripper()
    print("close_gripper:", res.ok, res.error)

    # Lift bowl
    for i in range(4):
        st = get_robot_state()
        p = st.end_effector_poses["primary"]
        lift_p = Pose(position=(p.position[0], p.position[1], p.position[2] + 0.05), quaternion_wxyz=p.quaternion_wxyz, frame="robot_base")
        res = move_to_pose(lift_p, tolerance=0.02, max_steps=150)
    print("lift_bowl:", res.ok, res.error)

# Step 3: Localize open drawer to place bowl
drawer_res = localize_object("open drawer", camera_name="agentview")
if not drawer_res.ok:
    drawer_res = localize_object("bottom drawer", camera_name="agentview")
print("localize_drawer:", drawer_res.ok, drawer_res.error)

if drawer_res.ok:
    d_pts = drawer_res.point_cloud.points
    dxs = sorted([p[0] for p in d_pts])
    dys = sorted([p[1] for p in d_pts])
    dzs = sorted([p[2] for p in d_pts])
    dn = len(d_pts)
    dx = dxs[dn // 2]
    dy = dys[dn // 2]
    dz_top = dzs[int(dn * 0.8)]

    st = get_robot_state()
    downward = st.end_effector_poses["primary"].quaternion_wxyz

    # Move above drawer interior
    above = Pose(position=(dx, dy, dz_top + 0.20), quaternion_wxyz=downward, frame="robot_base")
    res = move_to_pose(above, tolerance=0.03, max_steps=400)
    print("move_above_drawer:", res.ok, res.error)

    # Lower into drawer
    into = Pose(position=(dx, dy, dz_top + 0.08), quaternion_wxyz=downward, frame="robot_base")
    res = move_to_pose(into, tolerance=0.025, max_steps=300)
    print("move_into_drawer:", res.ok, res.error)

    # Release bowl
    res = open_gripper()
    print("release_bowl:", res.ok, res.error)

    # Retract upward
    st = get_robot_state()
    p = st.end_effector_poses["primary"]
    retract = Pose(position=(p.position[0], p.position[1], dz_top + 0.25), quaternion_wxyz=downward, frame="robot_base")
    res = move_to_pose(retract, tolerance=0.03, max_steps=300)
    print("retract_up:", res.ok, res.error)

# Step 4: Close the bottom drawer
res = close_gripper()
print("close_gripper_push:", res.ok, res.error)

handle_res = localize_object("drawer handle", camera_name="agentview")
if not handle_res.ok:
    handle_res = localize_object("open drawer", camera_name="agentview")
print("localize_handle:", handle_res.ok, handle_res.error)

cab_res = localize_object("cabinet", camera_name="agentview")
print("localize_cabinet:", cab_res.ok, cab_res.error)

if handle_res.ok:
    hp = handle_res.geometry.pose.position
    hx, hy, hz = hp[0], hp[1], hp[2]

    if cab_res.ok:
        cx = cab_res.geometry.pose.position[0]
        cy = cab_res.geometry.pose.position[1]
    else:
        cx = hx
        cy = hy + 0.20 if hy < 0 else hy - 0.20

    if cy > hy:
        start_y = hy - 0.08
        end_y = cy + 0.05
    else:
        start_y = hy + 0.08
        end_y = cy - 0.05

    st = get_robot_state()
    downward = st.end_effector_poses["primary"].quaternion_wxyz

    # Position behind the handle
    pre_push = Pose(position=(hx, start_y, hz), quaternion_wxyz=downward, frame="robot_base")
    res = move_to_pose(pre_push, tolerance=0.03, max_steps=350)
    print("pre_push_drawer:", res.ok, res.error)

    # Push drawer closed towards cabinet frame
    push_pose = Pose(position=(hx, end_y, hz), quaternion_wxyz=downward, frame="robot_base")
    res = move_to_pose(push_pose, tolerance=0.03, max_steps=450)
    print("push_drawer:", res.ok, res.error)
