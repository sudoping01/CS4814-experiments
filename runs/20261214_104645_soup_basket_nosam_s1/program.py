res_open = open_gripper()
print("open_gripper:", res_open.ok, res_open.error)

target = localize_object("alphabet soup", camera_name="agentview")
if not target.ok:
    target = localize_object("soup can", camera_name="agentview")
print("localize target:", target.ok, target.error)

if target.ok:
    t_pos = target.geometry.pose.position
    state = get_robot_state()
    downward = state.end_effector_poses["primary"].quaternion_wxyz

    pre_grasp = Pose(
        position=(t_pos[0], t_pos[1], t_pos[2] + 0.15),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res_pre = move_to_pose(pre_grasp, tolerance=0.02, max_steps=300)
    print("move_pregrasp:", res_pre.ok, res_pre.error)

    if res_pre.ok:
        grasp = Pose(
            position=(t_pos[0], t_pos[1], t_pos[2] + 0.01),
            quaternion_wxyz=downward,
            frame="robot_base",
        )
        res_grasp = move_to_pose(grasp, tolerance=0.01, max_steps=200)
        print("move_grasp:", res_grasp.ok, res_grasp.error)

        if res_grasp.ok:
            res_close = close_gripper()
            print("close_gripper:", res_close.ok, res_close.error)

            lift = Pose(
                position=(t_pos[0], t_pos[1], t_pos[2] + 0.25),
                quaternion_wxyz=downward,
                frame="robot_base",
            )
            res_lift = move_to_pose(lift, tolerance=0.02, max_steps=300)
            print("lift:", res_lift.ok, res_lift.error)

            if res_lift.ok:
                basket = localize_object("basket", camera_name="agentview")
                print("localize basket:", basket.ok, basket.error)

                if basket.ok:
                    b_pos = basket.geometry.pose.position
                    above_basket = Pose(
                        position=(b_pos[0], b_pos[1], b_pos[2] + 0.25),
                        quaternion_wxyz=downward,
                        frame="robot_base",
                    )
                    res_above = move_to_pose(
                        above_basket, tolerance=0.02, max_steps=300
                    )
                    print("move_above_basket:", res_above.ok, res_above.error)

                    if res_above.ok:
                        drop_pose = Pose(
                            position=(b_pos[0], b_pos[1], b_pos[2] + 0.15),
                            quaternion_wxyz=downward,
                            frame="robot_base",
                        )
                        res_drop = move_to_pose(
                            drop_pose, tolerance=0.02, max_steps=200
                        )
                        print("move_to_drop:", res_drop.ok, res_drop.error)

                        res_release = open_gripper()
                        print("release:", res_release.ok, res_release.error)

                        retract_pose = Pose(
                            position=(b_pos[0], b_pos[1], b_pos[2] + 0.30),
                            quaternion_wxyz=downward,
                            frame="robot_base",
                        )
                        res_retract = move_to_pose(
                            retract_pose, tolerance=0.03, max_steps=200
                        )
                        print("retract:", res_retract.ok, res_retract.error)
