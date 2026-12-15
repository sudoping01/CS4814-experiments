import math

# Open gripper initially
res = open_gripper()
print("open_gripper:", res.ok, res.error)

# Localize black bowl
bowl_res = localize_object("black bowl", camera_name="agentview")
if not bowl_res.ok:
    bowl_res = localize_object("bowl", camera_name="agentview")
print("localize_bowl:", bowl_res.ok, bowl_res.error)

if bowl_res.ok:
    pts = bowl_res.point_cloud.points
    n = len(pts)
    xs = sorted([float(p[0]) for p in pts])
    ys = sorted([float(p[1]) for p in pts])
    zs = sorted([float(p[2]) for p in pts])
    
    bowl_x = xs[n // 2]
    bowl_y = ys[n // 2]
    bowl_z = zs[int(n * 0.9)] - 0.025
    
    state = get_robot_state()
    downward = state.end_effector_poses["primary"].quaternion_wxyz
    
    # Pre-grasp above bowl
    pre_grasp = Pose(
        position=(bowl_x, bowl_y, bowl_z + 0.18),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res = move_to_pose(pre_grasp, tolerance=0.025, max_steps=400)
    print("pre_grasp_bowl:", res.ok, res.error)
    
    if res.ok:
        # Move down to grasp bowl
        grasp_pose = Pose(
            position=(bowl_x, bowl_y, bowl_z),
            quaternion_wxyz=downward,
            frame="robot_base",
        )
        res = move_to_pose(grasp_pose, tolerance=0.02, max_steps=350)
        print("grasp_bowl:", res.ok, res.error)
    
    if res.ok:
        res = close_gripper()
        print("close_gripper:", res.ok, res.error)
    
    # Lift bowl clear of table
    for step_idx in range(4):
        st = get_robot_state()
        cur_p = st.end_effector_poses["primary"]
        lift_p = Pose(
            position=(cur_p.position[0], cur_p.position[1], cur_p.position[2] + 0.05),
            quaternion_wxyz=cur_p.quaternion_wxyz,
            frame="robot_base",
        )
        res = move_to_pose(lift_p, tolerance=0.02, max_steps=200)
        print(f"lift_bowl_{step_idx}:", res.ok, res.error)
        if not res.ok:
            break

# Localize open bottom drawer
drawer_res = localize_object("bottom drawer", camera_name="agentview")
if not drawer_res.ok:
    drawer_res = localize_object("drawer", camera_name="agentview")
print("localize_drawer:", drawer_res.ok, drawer_res.error)

if drawer_res.ok:
    pts = drawer_res.point_cloud.points
    n = len(pts)
    xs = sorted([float(p[0]) for p in pts])
    ys = sorted([float(p[1]) for p in pts])
    zs = sorted([float(p[2]) for p in pts])
    
    drawer_x = xs[n // 2]
    drawer_y = ys[n // 2]
    drawer_z = zs[n // 4] + 0.08
    
    st = get_robot_state()
    cur_q = st.end_effector_poses["primary"].quaternion_wxyz
    
    # Move above open drawer
    above_drawer = Pose(
        position=(drawer_x, drawer_y, drawer_z + 0.18),
        quaternion_wxyz=cur_q,
        frame="robot_base",
    )
    res = move_to_pose(above_drawer, tolerance=0.03, max_steps=400)
    print("above_drawer:", res.ok, res.error)
    
    if res.ok:
        # Lower into drawer
        in_drawer = Pose(
            position=(drawer_x, drawer_y, drawer_z),
            quaternion_wxyz=cur_q,
            frame="robot_base",
        )
        res = move_to_pose(in_drawer, tolerance=0.025, max_steps=300)
        print("in_drawer:", res.ok, res.error)
    
    if res.ok:
        res = open_gripper()
        print("release_bowl:", res.ok, res.error)
    
    # Lift clear of drawer
    st = get_robot_state()
    cur_p = st.end_effector_poses["primary"]
    clear_drawer = Pose(
        position=(cur_p.position[0], cur_p.position[1], cur_p.position[2] + 0.20),
        quaternion_wxyz=cur_p.quaternion_wxyz,
        frame="robot_base",
    )
    res = move_to_pose(clear_drawer, tolerance=0.03, max_steps=300)
    print("clear_drawer:", res.ok, res.error)

# Localize handle / drawer face to push it closed
handle_res = localize_object("drawer handle", camera_name="agentview")
if not handle_res.ok:
    handle_res = localize_object("bottom drawer handle", camera_name="agentview")
if not handle_res.ok:
    handle_res = drawer_res

print("localize_handle:", handle_res.ok, handle_res.error)

if handle_res.ok:
    pts = handle_res.point_cloud.points
    n = len(pts)
    xs = sorted([float(p[0]) for p in pts])
    ys = sorted([float(p[1]) for p in pts])
    zs = sorted([float(p[2]) for p in pts])
    
    max_x = xs[int(n * 0.9)]
    handle_y = ys[n // 2]
    handle_z = zs[n // 2]
    
    st = get_robot_state()
    cur_q = st.end_effector_poses["primary"].quaternion_wxyz
    
    # Close gripper to push
    res = close_gripper()
    print("close_gripper_push:", res.ok, res.error)
    
    # Approach in front of drawer face
    approach_push = Pose(
        position=(max_x + 0.08, handle_y, handle_z + 0.02),
        quaternion_wxyz=cur_q,
        frame="robot_base",
    )
    res = move_to_pose(approach_push, tolerance=0.03, max_steps=400)
    print("approach_push:", res.ok, res.error)
    
    if res.ok:
        # Push drawer closed in -x direction
        push_pose = Pose(
            position=(max_x - 0.22, handle_y, handle_z + 0.02),
            quaternion_wxyz=cur_q,
            frame="robot_base",
        )
        res = move_to_pose(push_pose, tolerance=0.03, max_steps=450)
        print("push_drawer:", res.ok, res.error)
