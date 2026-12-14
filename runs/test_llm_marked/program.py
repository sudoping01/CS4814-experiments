# Open gripper before approaching target
open_gripper()

# Localize target object: alphabet soup
target = localize_object("alphabet soup", camera_name="agentview")

if target.ok:
    target_pos = target.geometry.pose.position
    state = get_robot_state()
    down_quat = state.end_effector_poses["primary"].quaternion_wxyz

    # Move to pre-grasp pose above the alphabet soup
    pregrasp_pose = Pose(
        position=(target_pos[0], target_pos[1], target_pos[2] + 0.15),
        quaternion_wxyz=down_quat,
        frame="robot_base",
    )
    res_pregrasp = move_to_pose(pregrasp_pose, tolerance=0.02, max_steps=120)

    if res_pregrasp.ok:
        # Move down to grasp position
        grasp_pose = Pose(
            position=(target_pos[0], target_pos[1], target_pos[2] + 0.01),
            quaternion_wxyz=down_quat,
            frame="robot_base",
        )
        res_grasp = move_to_pose(grasp_pose, tolerance=0.01, max_steps=120)

        if res_grasp.ok:
            # Grasp the object
            close_gripper()

            # Lift the object clear of surrounding items
            lift_pose = Pose(
                position=(target_pos[0], target_pos[1], target_pos[2] + 0.25),
                quaternion_wxyz=down_quat,
                frame="robot_base",
            )
            res_lift = move_to_pose(lift_pose, tolerance=0.02, max_steps=120)

            if res_lift.ok:
                # Localize destination: basket
                basket = localize_object("basket", camera_name="agentview")

                if basket.ok:
                    basket_pos = basket.geometry.pose.position

                    # Move above the basket
                    above_basket_pose = Pose(
                        position=(basket_pos[0], basket_pos[1], basket_pos[2] + 0.25),
                        quaternion_wxyz=down_quat,
                        frame="robot_base",
                    )
                    res_above = move_to_pose(above_basket_pose, tolerance=0.02, max_steps=120)

                    if res_above.ok:
                        # Lower object into basket
                        drop_pose = Pose(
                            position=(basket_pos[0], basket_pos[1], basket_pos[2] + 0.12),
                            quaternion_wxyz=down_quat,
                            frame="robot_base",
                        )
                        res_drop = move_to_pose(drop_pose, tolerance=0.02, max_steps=120)

                        if res_drop.ok:
                            # Release the object
                            open_gripper()

                            # Retreat end-effector
                            retreat_pose = Pose(
                                position=(basket_pos[0], basket_pos[1], basket_pos[2] + 0.30),
                                quaternion_wxyz=down_quat,
                                frame="robot_base",
                            )
                            move_to_pose(retreat_pose, tolerance=0.02, max_steps=120)
