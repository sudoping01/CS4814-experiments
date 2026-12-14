# Step 1: Open gripper before approach
res = open_gripper()
print("open_gripper:", res.ok, res.error)

# Step 2: Localize the milk carton
milk_loc = localize_object("milk carton", camera_name="agentview")
if not milk_loc.ok:
    milk_loc = localize_object("milk", camera_name="agentview")
print("localize_milk:", milk_loc.ok, milk_loc.error)

if milk_loc.ok:
    milk_pos = milk_loc.geometry.pose.position
    state = get_robot_state()
    downward = state.end_effector_poses["primary"].quaternion_wxyz

    grasp_x, grasp_y, grasp_z = milk_pos[0], milk_pos[1], milk_pos[2]

    # Pre-grasp above the milk carton
    pregrasp = Pose(
        position=(grasp_x, grasp_y, grasp_z + 0.15),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res = move_to_pose(pregrasp, tolerance=0.02, max_steps=200)
    print("move_pregrasp:", res.ok, res.error)

    if res.ok:
        # Lower to grasp position
        grasp_pose = Pose(
            position=(grasp_x, grasp_y, grasp_z + 0.02),
            quaternion_wxyz=downward,
            frame="robot_base",
        )
        res = move_to_pose(grasp_pose, tolerance=0.015, max_steps=150)
        print("move_grasp:", res.ok, res.error)

        if res.ok:
            # Grasp object
            res = close_gripper()
            print("close_gripper:", res.ok, res.error)

            # Lift object
            lift_pose = Pose(
                position=(grasp_x, grasp_y, grasp_z + 0.25),
                quaternion_wxyz=downward,
                frame="robot_base",
            )
            res = move_to_pose(lift_pose, tolerance=0.02, max_steps=150)
            print("lift:", res.ok, res.error)

            if res.ok:
                # Localize basket
                basket_loc = localize_object("basket", camera_name="agentview")
                print("localize_basket:", basket_loc.ok, basket_loc.error)

                if basket_loc.ok:
                    basket_pos = basket_loc.geometry.pose.position
                    bx, by, bz = basket_pos[0], basket_pos[1], basket_pos[2]

                    # Move above basket
                    above_basket = Pose(
                        position=(bx, by, bz + 0.25),
                        quaternion_wxyz=downward,
                        frame="robot_base",
                    )
                    res = move_to_pose(above_basket, tolerance=0.02, max_steps=200)
                    print("move_above_basket:", res.ok, res.error)

                    if res.ok:
                        # Lower into basket area
                        place_pose = Pose(
                            position=(bx, by, bz + 0.12),
                            quaternion_wxyz=downward,
                            frame="robot_base",
                        )
                        res = move_to_pose(place_pose, tolerance=0.02, max_steps=150)
                        print("move_place:", res.ok, res.error)

                        if res.ok:
                            # Release milk carton
                            res = open_gripper()
                            print("release:", res.ok, res.error)

                            # Retreat upward
                            retreat_pose = Pose(
                                position=(bx, by, bz + 0.30),
                                quaternion_wxyz=downward,
                                frame="robot_base",
                            )
                            res = move_to_pose(retreat_pose, tolerance=0.02, max_steps=150)
                            print("retreat:", res.ok, res.error)
