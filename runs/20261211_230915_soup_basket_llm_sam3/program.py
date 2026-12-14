res = open_gripper()
print("open_gripper:", res.ok, res.error)

milk = localize_object("red milk box", camera_name="agentview")
if not milk.ok:
    milk = localize_object("milk carton", camera_name="agentview")
print("localize milk:", milk.ok, milk.error)

if milk.ok:
    center = milk.geometry.pose.position
    state = get_robot_state()
    quat = state.end_effector_poses["primary"].quaternion_wxyz

    pregrasp_pose = Pose(
        position=(center[0], center[1], center[2] + 0.15),
        quaternion_wxyz=quat,
        frame="robot_base",
    )
    res = move_to_pose(pregrasp_pose, tolerance=0.02, max_steps=200)
    print("move_to_pregrasp:", res.ok, res.error)

    grasp_pose = Pose(
        position=(center[0], center[1], center[2] + 0.01),
        quaternion_wxyz=quat,
        frame="robot_base",
    )
    res = move_to_pose(grasp_pose, tolerance=0.015, max_steps=150)
    print("move_to_grasp:", res.ok, res.error)

    res = close_gripper()
    print("close_gripper:", res.ok, res.error)

    state = get_robot_state()
    quat = state.end_effector_poses["primary"].quaternion_wxyz
    lift_pose = Pose(
        position=(center[0], center[1], center[2] + 0.25),
        quaternion_wxyz=quat,
        frame="robot_base",
    )
    res = move_to_pose(lift_pose, tolerance=0.02, max_steps=150)
    print("lift_object:", res.ok, res.error)

basket = localize_object("basket", camera_name="agentview")
print("localize basket:", basket.ok, basket.error)

if basket.ok:
    b_center = basket.geometry.pose.position
    state = get_robot_state()
    quat = state.end_effector_poses["primary"].quaternion_wxyz

    above_basket = Pose(
        position=(b_center[0], b_center[1], b_center[2] + 0.25),
        quaternion_wxyz=quat,
        frame="robot_base",
    )
    res = move_to_pose(above_basket, tolerance=0.02, max_steps=200)
    print("move_above_basket:", res.ok, res.error)

    drop_pose = Pose(
        position=(b_center[0], b_center[1], b_center[2] + 0.12),
        quaternion_wxyz=quat,
        frame="robot_base",
    )
    res = move_to_pose(drop_pose, tolerance=0.02, max_steps=150)
    print("move_drop_pose:", res.ok, res.error)

    res = open_gripper()
    print("open_gripper_release:", res.ok, res.error)

    state = get_robot_state()
    quat = state.end_effector_poses["primary"].quaternion_wxyz
    retreat_pose = Pose(
        position=(b_center[0], b_center[1], b_center[2] + 0.30),
        quaternion_wxyz=quat,
        frame="robot_base",
    )
    res = move_to_pose(retreat_pose, tolerance=0.02, max_steps=150)
    print("retreat:", res.ok, res.error)
