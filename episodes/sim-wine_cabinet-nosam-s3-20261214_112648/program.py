res_open = open_gripper()
print("open_gripper:", res_open.ok)

bottle = localize_object("wine bottle", camera_name="agentview")
if not bottle.ok:
    bottle = localize_object("bottle", camera_name="agentview")
print("bottle localization:", bottle.ok)

if bottle.ok:
    pts = bottle.point_cloud.points
    xs = sorted([p[0] for p in pts])
    ys = sorted([p[1] for p in pts])
    zs = sorted([p[2] for p in pts])
    n = len(pts)
    cx = xs[n // 2]
    cy = ys[n // 2]
    max_z = zs[-1]
    min_z = zs[0]

    grasp_z = max_z - 0.06
    bottle_bottom_offset = grasp_z - min_z

    state = get_robot_state()
    downward = state.end_effector_poses["primary"].quaternion_wxyz

    pregrasp = Pose(
        position=(cx, cy, grasp_z + 0.15),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res_pre = move_to_pose(pregrasp, tolerance=0.025, max_steps=400)
    print("move pregrasp:", res_pre.ok)

    if res_pre.ok:
        grasp = Pose(
            position=(cx, cy, grasp_z),
            quaternion_wxyz=downward,
            frame="robot_base",
        )
        res_grasp = move_to_pose(grasp, tolerance=0.02, max_steps=350)
        print("move grasp:", res_grasp.ok)

        if res_grasp.ok:
            res_close = close_gripper()
            print("close gripper:", res_close.ok)

            for lift_i in range(4):
                st = get_robot_state()
                cur_p = st.end_effector_poses["primary"]
                lift_p = Pose(
                    position=(cur_p.position[0], cur_p.position[1], cur_p.position[2] + 0.05),
                    quaternion_wxyz=cur_p.quaternion_wxyz,
                    frame="robot_base",
                )
                res_lift = move_to_pose(lift_p, tolerance=0.02, max_steps=150)
                print("lift step:", res_lift.ok)
                if not res_lift.ok:
                    break

            drawer = localize_object("drawer", camera_name="agentview")
            if not drawer.ok:
                drawer = localize_object("dark drawer cabinet", camera_name="agentview")
            print("drawer localization:", drawer.ok)

            if drawer.ok:
                d_pts = drawer.point_cloud.points
                d_zs = sorted([p[2] for p in d_pts])
                d_max_z = d_zs[-1]
                top_pts = [p for p in d_pts if p[2] > d_max_z - 0.05]
                if top_pts:
                    d_cx = sum(p[0] for p in top_pts) / len(top_pts)
                    d_cy = sum(p[1] for p in top_pts) / len(top_pts)
                else:
                    d_xs = sorted([p[0] for p in d_pts])
                    d_ys = sorted([p[1] for p in d_pts])
                    d_cx = d_xs[len(d_xs) // 2]
                    d_cy = d_ys[len(d_ys) // 2]

                st = get_robot_state()
                cur_rot = st.end_effector_poses["primary"].quaternion_wxyz

                above = Pose(
                    position=(d_cx, d_cy, d_max_z + bottle_bottom_offset + 0.20),
                    quaternion_wxyz=cur_rot,
                    frame="robot_base",
                )
                res_above = move_to_pose(above, tolerance=0.03, max_steps=400)
                print("move above drawer:", res_above.ok)

                if res_above.ok:
                    target_place_z = d_max_z + bottle_bottom_offset + 0.03
                    place_pose = Pose(
                        position=(d_cx, d_cy, target_place_z),
                        quaternion_wxyz=cur_rot,
                        frame="robot_base",
                    )
                    res_place = move_to_pose(place_pose, tolerance=0.02, max_steps=350)
                    print("move to place pose:", res_place.ok)

                    res_rel = open_gripper()
                    print("release object:", res_rel.ok)

                    retreat = Pose(
                        position=(d_cx, d_cy, target_place_z + 0.15),
                        quaternion_wxyz=cur_rot,
                        frame="robot_base",
                    )
                    res_ret = move_to_pose(retreat, tolerance=0.03, max_steps=200)
                    print("retreat:", res_ret.ok)
