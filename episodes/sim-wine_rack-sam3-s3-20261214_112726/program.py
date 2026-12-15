import math

res_open = open_gripper()
print("open_gripper:", res_open.ok, res_open.error)

bottle_loc = localize_object("wine bottle", camera_name="agentview")
if not bottle_loc.ok:
    bottle_loc = localize_object("bottle", camera_name="agentview")
print("localize_bottle:", bottle_loc.ok, bottle_loc.error)

if bottle_loc.ok:
    pts = bottle_loc.point_cloud.points
    xs = sorted([float(p[0]) for p in pts])
    ys = sorted([float(p[1]) for p in pts])
    zs = sorted([float(p[2]) for p in pts])
    n = len(pts)

    grasp_x = xs[n // 2]
    grasp_y = ys[n // 2]
    grasp_z = zs[int(n * 0.65)]

    grasp_pos = (grasp_x, grasp_y, grasp_z)

    state = get_robot_state()
    quat_down = state.end_effector_poses["primary"].quaternion_wxyz

    pregrasp_pos = (grasp_x, grasp_y, grasp_z + 0.15)
    pregrasp_pose = Pose(
        position=pregrasp_pos, quaternion_wxyz=quat_down, frame="robot_base"
    )
    res_pregrasp = move_to_pose(pregrasp_pose, tolerance=0.025, max_steps=400)
    print("move_pregrasp:", res_pregrasp.ok, res_pregrasp.error)

    if res_pregrasp.ok:
        grasp_pose = Pose(
            position=grasp_pos, quaternion_wxyz=quat_down, frame="robot_base"
        )
        res_grasp = move_to_pose(grasp_pose, tolerance=0.02, max_steps=350)
        print("move_grasp:", res_grasp.ok, res_grasp.error)

        if res_grasp.ok:
            res_close = close_gripper()
            print("close_gripper:", res_close.ok, res_close.error)

            lift_ok = True
            for i in range(4):
                st = get_robot_state()
                cur_p = st.end_effector_poses["primary"].position
                cur_q = st.end_effector_poses["primary"].quaternion_wxyz
                lift_p = Pose(
                    position=(cur_p[0], cur_p[1], cur_p[2] + 0.05),
                    quaternion_wxyz=cur_q,
                    frame="robot_base",
                )
                res_lift = move_to_pose(lift_p, tolerance=0.02, max_steps=200)
                print(f"lift_{i}:", res_lift.ok, res_lift.error)
                if not res_lift.ok:
                    lift_ok = False
                    break

            if lift_ok:
                rack_loc = localize_object(
                    "wooden rack", camera_name="agentview"
                )
                if not rack_loc.ok:
                    rack_loc = localize_object("rack", camera_name="agentview")
                print("localize_rack:", rack_loc.ok, rack_loc.error)

                if rack_loc.ok:
                    r_pts = rack_loc.point_cloud.points
                    r_xs = sorted([float(p[0]) for p in r_pts])
                    r_ys = sorted([float(p[1]) for p in r_pts])
                    r_zs = sorted([float(p[2]) for p in r_pts])
                    r_n = len(r_pts)

                    rack_x = r_xs[r_n // 2]
                    rack_y = r_ys[r_n // 2]
                    rack_z = r_zs[int(r_n * 0.75)] + 0.10

                    st = get_robot_state()
                    cur_q = st.end_effector_poses["primary"].quaternion_wxyz

                    above_rack_pose = Pose(
                        position=(rack_x, rack_y, rack_z + 0.15),
                        quaternion_wxyz=cur_q,
                        frame="robot_base",
                    )
                    res_above = move_to_pose(
                        above_rack_pose, tolerance=0.03, max_steps=400
                    )
                    print("move_above_rack:", res_above.ok, res_above.error)

                    if res_above.ok:
                        place_pose = Pose(
                            position=(rack_x, rack_y, rack_z),
                            quaternion_wxyz=cur_q,
                            frame="robot_base",
                        )
                        res_place = move_to_pose(
                            place_pose, tolerance=0.025, max_steps=350
                        )
                        print("move_place:", res_place.ok, res_place.error)

                        res_open2 = open_gripper()
                        print(
                            "open_gripper_final:",
                            res_open2.ok,
                            res_open2.error,
                        )

                        st = get_robot_state()
                        cur_p = st.end_effector_poses["primary"].position
                        cur_q = st.end_effector_poses["primary"].quaternion_wxyz
                        retreat_pose = Pose(
                            position=(cur_p[0], cur_p[1], cur_p[2] + 0.15),
                            quaternion_wxyz=cur_q,
                            frame="robot_base",
                        )
                        res_retreat = move_to_pose(
                            retreat_pose, tolerance=0.03, max_steps=250
                        )
                        print("retreat:", res_retreat.ok, res_retreat.error)
