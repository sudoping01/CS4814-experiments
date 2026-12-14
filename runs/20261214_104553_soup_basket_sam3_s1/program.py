import math

# Open gripper initially
res = open_gripper()
print("open_gripper:", res.ok, res.error)

# Get default downward orientation from initial robot state
state = get_robot_state()
downward_quat = state.end_effector_poses["primary"].quaternion_wxyz

# Localize target object: alphabet soup
soup_res = localize_object("alphabet soup", camera_name="agentview")
print("localize soup:", soup_res.ok, soup_res.error)
if not soup_res.ok:
    soup_res = localize_object("soup can", camera_name="agentview")
    print("localize soup fallback:", soup_res.ok, soup_res.error)

if soup_res.ok:
    soup_pos = soup_res.geometry.pose.position

    # 1. Approach pre-grasp position above the alphabet soup
    pre_grasp = Pose(
        position=(soup_pos[0], soup_pos[1], soup_pos[2] + 0.15),
        quaternion_wxyz=downward_quat,
        frame="robot_base",
    )
    res = move_to_pose(pre_grasp, tolerance=0.02, max_steps=200)
    print("move_to_pre_grasp:", res.ok, res.error)

    # 2. Descend to grasp position
    grasp_pose = Pose(
        position=(soup_pos[0], soup_pos[1], soup_pos[2] + 0.01),
        quaternion_wxyz=downward_quat,
        frame="robot_base",
    )
    res = move_to_pose(grasp_pose, tolerance=0.015, max_steps=200)
    print("move_to_grasp:", res.ok, res.error)

    # 3. Close gripper to grab object
    res = close_gripper()
    print("close_gripper:", res.ok, res.error)

    # 4. Lift the object up
    lift_pose = Pose(
        position=(soup_pos[0], soup_pos[1], soup_pos[2] + 0.25),
        quaternion_wxyz=downward_quat,
        frame="robot_base",
    )
    res = move_to_pose(lift_pose, tolerance=0.02, max_steps=200)
    print("lift_object:", res.ok, res.error)

    # 5. Localize target location: basket
    basket_res = localize_object("basket", camera_name="agentview")
    print("localize basket:", basket_res.ok, basket_res.error)

    if basket_res.ok:
        basket_pos = basket_res.geometry.pose.position

        # Move above basket
        above_basket = Pose(
            position=(basket_pos[0], basket_pos[1], basket_pos[2] + 0.25),
            quaternion_wxyz=downward_quat,
            frame="robot_base",
        )
        res = move_to_pose(above_basket, tolerance=0.02, max_steps=250)
        print("move_above_basket:", res.ok, res.error)

        # Lower into basket opening
        lower_basket = Pose(
            position=(basket_pos[0], basket_pos[1], basket_pos[2] + 0.12),
            quaternion_wxyz=downward_quat,
            frame="robot_base",
        )
        res = move_to_pose(lower_basket, tolerance=0.02, max_steps=200)
        print("lower_into_basket:", res.ok, res.error)

        # Open gripper to place object
        res = open_gripper()
        print("open_gripper_release:", res.ok, res.error)

        # Retreat upward
        retreat = Pose(
            position=(basket_pos[0], basket_pos[1], basket_pos[2] + 0.30),
            quaternion_wxyz=downward_quat,
            frame="robot_base",
        )
        res = move_to_pose(retreat, tolerance=0.02, max_steps=200)
        print("retreat:", res.ok, res.error)
