# Open gripper at start
res = open_gripper()
print("open_gripper:", res.ok, res.error)

state = get_robot_state()
down_quat = state.end_effector_poses["primary"].quaternion_wxyz

# Localize the alphabet soup can
loc_soup = localize_object("alphabet soup", camera_name="agentview")
print("localize alphabet soup:", loc_soup.ok, loc_soup.error)

if not loc_soup.ok:
    loc_soup = localize_object("soup can", camera_name="agentview")
    print("localize soup can fallback:", loc_soup.ok, loc_soup.error)

if loc_soup.ok:
    soup_pos = loc_soup.geometry.pose.position

    # Approach from above
    pre_grasp = Pose(
        position=(soup_pos[0], soup_pos[1], soup_pos[2] + 0.15),
        quaternion_wxyz=down_quat,
        frame="robot_base",
    )
    res = move_to_pose(pre_grasp, tolerance=0.02, max_steps=120)
    print("pre_grasp move:", res.ok, res.error)

    # Move down to grasp position
    grasp_pose = Pose(
        position=(soup_pos[0], soup_pos[1], soup_pos[2] + 0.02),
        quaternion_wxyz=down_quat,
        frame="robot_base",
    )
    res = move_to_pose(grasp_pose, tolerance=0.015, max_steps=120)
    print("grasp move:", res.ok, res.error)

    # Close gripper to grasp
    res = close_gripper()
    print("close_gripper:", res.ok, res.error)

    # Lift object
    lift_pose = Pose(
        position=(soup_pos[0], soup_pos[1], soup_pos[2] + 0.22),
        quaternion_wxyz=down_quat,
        frame="robot_base",
    )
    res = move_to_pose(lift_pose, tolerance=0.02, max_steps=120)
    print("lift move:", res.ok, res.error)

    # Localize basket
    loc_basket = localize_object("basket", camera_name="agentview")
    print("localize basket:", loc_basket.ok, loc_basket.error)

    if loc_basket.ok:
        basket_pos = loc_basket.geometry.pose.position

        # Move above basket
        above_basket = Pose(
            position=(basket_pos[0], basket_pos[1], basket_pos[2] + 0.25),
            quaternion_wxyz=down_quat,
            frame="robot_base",
        )
        res = move_to_pose(above_basket, tolerance=0.02, max_steps=120)
        print("above_basket move:", res.ok, res.error)

        # Lower inside basket
        lower_basket = Pose(
            position=(basket_pos[0], basket_pos[1], basket_pos[2] + 0.12),
            quaternion_wxyz=down_quat,
            frame="robot_base",
        )
        res = move_to_pose(lower_basket, tolerance=0.02, max_steps=120)
        print("lower_basket move:", res.ok, res.error)

        # Release object
        res = open_gripper()
        print("open_gripper release:", res.ok, res.error)

        # Retreat upward
        retreat = Pose(
            position=(basket_pos[0], basket_pos[1], basket_pos[2] + 0.30),
            quaternion_wxyz=down_quat,
            frame="robot_base",
        )
        res = move_to_pose(retreat, tolerance=0.02, max_steps=120)
        print("retreat move:", res.ok, res.error)
