import math

res_open = open_gripper()
print("open_gripper:", res_open.ok, res_open.error)

loc_bottle = localize_object("wine bottle", camera_name="agentview")
if not loc_bottle.ok:
    loc_bottle = localize_object("black bottle", camera_name="agentview")
print("localize_bottle:", loc_bottle.ok, loc_bottle.error)

if loc_bottle.ok:
    pts = loc_bottle.point_cloud.points
    xs = sorted([float(p[0]) for p in pts])
    ys = sorted([float(p[1]) for p in pts])
    zs = sorted([float(p[2]) for p in pts])
    n = len(pts)

    x_b = sum(xs) / n
    y_b = sum(ys) / n
    z_b = zs[-1] - 0.05

    ee_pose = get_robot_state().end_effector_poses["primary"]
    quat = ee_pose.quaternion_wxyz

    pregrasp_pose = Pose(
        position=(x_b, y_b, z_b + 0.15),
        quaternion_wxyz=quat,
        frame="robot_base",
    )
    res_pregrasp = move_to_pose(pregrasp_pose, tolerance=0.025, max_steps=400)
    print("pregrasp:", res_pregrasp.ok, res_pregrasp.error)

    if res_pregrasp.ok:
        grasp_pose = Pose(
            position=(x_b, y_b, z_b),
            quaternion_wxyz=quat,
            frame="robot_base",
        )
        res_grasp = move_to_pose(grasp_pose, tolerance=0.02, max_steps=350)
        print("move_to_grasp:", res_grasp.ok, res_grasp.error)

        if res_grasp.ok:
            res_close = close_gripper()
            print("close_gripper:", res_close.ok, res_close.error)

            lift_ok = True
            for i in range(4):
                curr_pose = get_robot_state().end_effector_poses["primary"]
                lift_p = Pose(
                    position=(curr_pose.position[0], curr_pose.position[1], curr_pose.position[2] + 0.05),
                    quaternion_wxyz=curr_pose.quaternion_wxyz,
                    frame="robot_base",
                )
                res_lift = move_to_pose(lift_p, tolerance=0.02, max_steps=200)
                print("lift:", res_lift.ok, res_lift.error)
                if not res_lift.ok:
                    lift_ok = False
                    break

            if lift_ok:
                loc_drawer = localize_object("drawer", camera_name="agentview")
                if not loc_drawer.ok:
                    loc_drawer = localize_object("top of the drawer", camera_name="agentview")
                print("localize_drawer:", loc_drawer.ok, loc_drawer.error)

                if loc_drawer.ok:
                    d_pts = loc_drawer.point_cloud.points
                    d_xs = sorted([float(p[0]) for p in d_pts])
                    d_ys = sorted([float(p[1]) for p in d_pts])
                    d_zs = sorted([float(p[2]) for p in d_pts])
                    d_n = len(d_pts)

                    d_x = sum(d_xs) / d_n
                    d_y = sum(d_ys) / d_n
                    d_z_top = d_zs[-1]

                    bottle_height_below_grasp = z_b - zs[0]
                    target_ee_z = d_z_top + bottle_height_below_grasp + 0.04

                    curr_pose = get_robot_state().end_effector_poses["primary"]

                    above_drawer = Pose(
                        position=(d_x, d_y, target_ee_z + 0.15),
                        quaternion_wxyz=curr_pose.quaternion_wxyz,
                        frame="robot_base",
                    )
                    res_above = move_to_pose(above_drawer, tolerance=0.03, max_steps=400)
                    print("move_above_drawer:", res_above.ok, res_above.error)

                    if res_above.ok:
                        place_pose = Pose(
                            position=(d_x, d_y, target_ee_z),
                            quaternion_wxyz=curr_pose.quaternion_wxyz,
                            frame="robot_base",
                        )
                        res_place = move_to_pose(place_pose, tolerance=0.02, max_steps=350)
                        print("move_to_place:", res_place.ok, res_place.error)

                        if res_place.ok:
                            res_release = open_gripper()
                            print("open_gripper_release:", res_release.ok, res_release.error)

                            curr_pose = get_robot_state().end_effector_poses["primary"]
                            retreat_pose = Pose(
                                position=(curr_pose.position[0], curr_pose.position[1], curr_pose.position[2] + 0.15),
                                quaternion_wxyz=curr_pose.quaternion_wxyz,
                                frame="robot_base",
                            )
                            res_retreat = move_to_pose(retreat_pose, tolerance=0.03, max_steps=300)
                            print("retreat:", res_retreat.ok, res_retreat.error)
