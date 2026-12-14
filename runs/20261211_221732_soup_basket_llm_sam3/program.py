# Open the gripper first
res_open = open_gripper()
print("open_gripper:", res_open.ok, res_open.error)

# Localize the alphabet soup
soup_loc = localize_object("alphabet soup", camera_name="agentview")
if not soup_loc.ok:
    soup_loc = localize_object("alphabet soup can", camera_name="agentview")
if not soup_loc.ok:
    soup_loc = localize_object("soup can", camera_name="agentview")

print("soup_loc:", soup_loc.ok, soup_loc.error)

if soup_loc.ok:
    soup_pos = soup_loc.geometry.pose.position
    state = get_robot_state()
    downward_quat = state.end_effector_poses["primary"].quaternion_wxyz

    # Approach from above (pre-grasp)
    pregrasp_pose = Pose(
        position=(soup_pos[0], soup_pos[1], soup_pos[2] + 0.15),
        quaternion_wxyz=downward_quat,
        frame="robot_base",
    )
    res_pre = move_to_pose(pregrasp_pose, tolerance=0.02, max_steps=200)
    print("pregrasp:", res_pre.ok, res_pre.error)

    # Move down to grasp
    grasp_pose = Pose(
        position=(soup_pos[0], soup_pos[1], soup_pos[2] + 0.01),
        quaternion_wxyz=downward_quat,
        frame="robot_base",
    )
    res_grasp_move = move_to_pose(grasp_pose, tolerance=0.015, max_steps=150)
    print("grasp_move:", res_grasp_move.ok, res_grasp_move.error)

    # Close gripper to pick up
    res_close = close_gripper()
    print("close_gripper:", res_close.ok, res_close.error)

    # Lift the object up
    lift_pose = Pose(
        position=(soup_pos[0], soup_pos[1], soup_pos[2] + 0.22),
        quaternion_wxyz=downward_quat,
        frame="robot_base",
    )
    res_lift = move_to_pose(lift_pose, tolerance=0.02, max_steps=150)
    print("lift:", res_lift.ok, res_lift.error)

    # Localize the basket
    basket_loc = localize_object("basket", camera_name="agentview")
    if not basket_loc.ok:
        basket_loc = localize_object("wooden basket", camera_name="agentview")

    print("basket_loc:", basket_loc.ok, basket_loc.error)

    if basket_loc.ok:
        basket_pos = basket_loc.geometry.pose.position

        # Move above basket
        above_basket = Pose(
            position=(basket_pos[0], basket_pos[1], basket_pos[2] + 0.25),
            quaternion_wxyz=downward_quat,
            frame="robot_base",
        )
        res_above = move_to_pose(above_basket, tolerance=0.025, max_steps=200)
        print("above_basket:", res_above.ok, res_above.error)

        # Lower slightly into basket opening
        place_pose = Pose(
            position=(basket_pos[0], basket_pos[1], basket_pos[2] + 0.15),
            quaternion_wxyz=downward_quat,
            frame="robot_base",
        )
        res_place = move_to_pose(place_pose, tolerance=0.02, max_steps=150)
        print("place_move:", res_place.ok, res_place.error)

        # Release object
        res_release = open_gripper()
        print("release:", res_release.ok, res_release.error)

        # Retreat upward
        retreat_pose = Pose(
            position=(basket_pos[0], basket_pos[1], basket_pos[2] + 0.30),
            quaternion_wxyz=downward_quat,
            frame="robot_base",
        )
        res_retreat = move_to_pose(retreat_pose, tolerance=0.03, max_steps=150)
        print("retreat:", res_retreat.ok, res_retreat.error)
