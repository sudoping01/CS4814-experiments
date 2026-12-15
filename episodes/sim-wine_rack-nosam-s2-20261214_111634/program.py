import math

# Step 1: Open gripper
res_open = open_gripper()
print("open_gripper:", res_open.ok, res_open.error)

# Step 2: Localize wine bottle
bottle_res = localize_object("wine bottle", camera_name="agentview")
if not bottle_res.ok:
    bottle_res = localize_object("bottle", camera_name="agentview")
print("localize bottle:", bottle_res.ok, bottle_res.error)

if bottle_res.ok:
    pts = bottle_res.point_cloud.points
    n = len(pts)
    xs = sorted([p[0] for p in pts])
    ys = sorted([p[1] for p in pts])
    zs = sorted([p[2] for p in pts])

    cx = xs[n // 2]
    cy = ys[n // 2]
    max_z = zs[-1]
    grasp_z = max_z - 0.04

    state = get_robot_state()
    downward = state.end_effector_poses["primary"].quaternion_wxyz

    # Pre-grasp above bottle
    pre_grasp = Pose(
        position=(cx, cy, grasp_z + 0.18),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res_pre = move_to_pose(pre_grasp, tolerance=0.025, max_steps=400)
    print("move pre_grasp:", res_pre.ok, res_pre.error)

    if res_pre.ok:
        # Move down to grasp position
        grasp_pose = Pose(
            position=(cx, cy, grasp_z),
            quaternion_wxyz=downward,
            frame="robot_base",
        )
        res_grasp = move_to_pose(grasp_pose, tolerance=0.02, max_steps=350)
        print("move grasp:", res_grasp.ok, res_grasp.error)

        if res_grasp.ok:
            res_close = close_gripper()
            print("close gripper:", res_close.ok, res_close.error)

            # Lift bottle in steps
            lift_ok = res_close.ok
            for step_idx in range(4):
                if not lift_ok:
                    break
                st = get_robot_state()
                cur = st.end_effector_poses["primary"]
                lift_pose = Pose(
                    position=(
                        cur.position[0],
                        cur.position[1],
                        cur.position[2] + 0.05,
                    ),
                    quaternion_wxyz=cur.quaternion_wxyz,
                    frame="robot_base",
                )
                res_lift = move_to_pose(
                    lift_pose, tolerance=0.02, max_steps=150
                )
                print("lift step:", res_lift.ok, res_lift.error)
                lift_ok = res_lift.ok

            # Step 3: Localize rack and place bottle
            if lift_ok:
                rack_res = localize_object(
                    "wooden rack", camera_name="agentview"
                )
                if not rack_res.ok:
                    rack_res = localize_object("rack", camera_name="agentview")
                print("localize rack:", rack_res.ok, rack_res.error)

                if rack_res.ok:
                    r_pts = rack_res.point_cloud.points
                    rn = len(r_pts)
                    r_xs = sorted([p[0] for p in r_pts])
                    r_ys = sorted([p[1] for p in r_pts])
                    r_zs = sorted([p[2] for p in r_pts])

                    rcx = r_xs[rn // 2]
                    rcy = r_ys[rn // 2]
                    top_rz = r_zs[int(rn * 0.75)]

                    st = get_robot_state()
                    cur = st.end_effector_poses["primary"]

                    # Waypoint high above current location
                    high_wp = Pose(
                        position=(
                            cur.position[0],
                            cur.position[1],
                            max(cur.position[2], top_rz + 0.25),
                        ),
                        quaternion_wxyz=cur.quaternion_wxyz,
                        frame="robot_base",
                    )
                    res_high = move_to_pose(
                        high_wp, tolerance=0.03, max_steps=350
                    )
                    print("move high wp:", res_high.ok, res_high.error)

                    if res_high.ok:
                        # Position above rack
                        above_rack = Pose(
                            position=(rcx, rcy, top_rz + 0.20),
                            quaternion_wxyz=cur.quaternion_wxyz,
                            frame="robot_base",
                        )
                        res_above = move_to_pose(
                            above_rack, tolerance=0.03, max_steps=400
                        )
                        print("move above rack:", res_above.ok, res_above.error)

                        if res_above.ok:
                            # Lower onto rack
                            place_pose = Pose(
                                position=(rcx, rcy, top_rz + 0.06),
                                quaternion_wxyz=cur.quaternion_wxyz,
                                frame="robot_base",
                            )
                            res_place = move_to_pose(
                                place_pose, tolerance=0.025, max_steps=300
                            )
                            print(
                                "move place pose:",
                                res_place.ok,
                                res_place.error,
                            )

                            # Release
                            res_rel = open_gripper()
                            print("open gripper:", res_rel.ok, res_rel.error)

                            # Retreat
                            st = get_robot_state()
                            cur = st.end_effector_poses["primary"]
                            retreat = Pose(
                                position=(
                                    cur.position[0],
                                    cur.position[1],
                                    cur.position[2] + 0.15,
                                ),
                                quaternion_wxyz=cur.quaternion_wxyz,
                                frame="robot_base",
                            )
                            res_ret = move_to_pose(
                                retreat, tolerance=0.03, max_steps=250
                            )
                            print("retreat:", res_ret.ok, res_ret.error)
