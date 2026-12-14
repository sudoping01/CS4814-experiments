import math

# Step 1: Open gripper
res_open = open_gripper()
print("open_gripper:", res_open.ok, res_open.error)

# Step 2: Localize the alphabet soup
loc_soup = localize_object("alphabet soup", camera_name="agentview")
if not loc_soup.ok:
    loc_soup = localize_object("soup can", camera_name="agentview")
print("localize_soup:", loc_soup.ok, loc_soup.error)

if loc_soup.ok:
    soup_pos = loc_soup.geometry.pose.position
    grasp_x, grasp_y, grasp_z = soup_pos[0], soup_pos[1], soup_pos[2]

    state = get_robot_state()
    downward = state.end_effector_poses["primary"].quaternion_wxyz

    # Step 3: Move to pre-grasp pose above the alphabet soup
    pre_grasp_pose = Pose(
        position=(grasp_x, grasp_y, grasp_z + 0.15),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res_pre = move_to_pose(pre_grasp_pose, tolerance=0.02, max_steps=150)
    print("pre_grasp:", res_pre.ok, res_pre.error)

    if res_pre.ok:
        # Step 4: Move down to grasp pose
        grasp_pose = Pose(
            position=(grasp_x, grasp_y, grasp_z),
            quaternion_wxyz=downward,
            frame="robot_base",
        )
        res_grasp = move_to_pose(grasp_pose, tolerance=0.015, max_steps=120)
        print("move_grasp:", res_grasp.ok, res_grasp.error)

        if res_grasp.ok:
            # Step 5: Close gripper to pick up soup
            res_close = close_gripper()
            print("close_gripper:", res_close.ok, res_close.error)

            # Step 6: Lift the soup
            state = get_robot_state()
            curr_pos = state.end_effector_poses["primary"].position
            lift_pose = Pose(
                position=(curr_pos[0], curr_pos[1], curr_pos[2] + 0.20),
                quaternion_wxyz=downward,
                frame="robot_base",
            )
            res_lift = move_to_pose(lift_pose, tolerance=0.02, max_steps=150)
            print("lift:", res_lift.ok, res_lift.error)

            if res_lift.ok:
                # Step 7: Localize basket
                loc_basket = localize_object("basket", camera_name="agentview")
                print("localize_basket:", loc_basket.ok, loc_basket.error)

                if loc_basket.ok:
                    basket_pos = loc_basket.geometry.pose.position
                    basket_x, basket_y, basket_z = basket_pos[0], basket_pos[1], basket_pos[2]

                    # Step 8: Move above the basket
                    above_basket_pose = Pose(
                        position=(basket_x, basket_y, basket_z + 0.25),
                        quaternion_wxyz=downward,
                        frame="robot_base",
                    )
                    res_above = move_to_pose(above_basket_pose, tolerance=0.025, max_steps=200)
                    print("move_above_basket:", res_above.ok, res_above.error)

                    if res_above.ok:
                        # Step 9: Lower into basket placement height
                        lower_basket_pose = Pose(
                            position=(basket_x, basket_y, basket_z + 0.15),
                            quaternion_wxyz=downward,
                            frame="robot_base",
                        )
                        res_lower = move_to_pose(lower_basket_pose, tolerance=0.02, max_steps=120)
                        print("lower_basket:", res_lower.ok, res_lower.error)

                        # Step 10: Open gripper to release object
                        res_release = open_gripper()
                        print("release_gripper:", res_release.ok, res_release.error)

                        # Step 11: Retreat upward
                        retreat_pose = Pose(
                            position=(basket_x, basket_y, basket_z + 0.30),
                            quaternion_wxyz=downward,
                            frame="robot_base",
                        )
                        res_retreat = move_to_pose(retreat_pose, tolerance=0.03, max_steps=150)
                        print("retreat:", res_retreat.ok, res_retreat.error)
