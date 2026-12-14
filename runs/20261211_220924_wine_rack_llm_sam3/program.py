report = {}

# Ensure gripper is open before approach
open_gripper()

# 1. Localize the wine bottle
bottle = localize_object("wine bottle", camera_name="agentview")
if not bottle.ok:
    bottle = localize_object("bottle", camera_name="agentview")
report["bottle_localized"] = bottle.ok

if bottle.ok:
    pts = bottle.point_cloud.points
    xs = sorted([float(p[0]) for p in pts])
    ys = sorted([float(p[1]) for p in pts])
    zs = sorted([float(p[2]) for p in pts])
    n = len(pts)

    # Use median position for grasp center
    gx = xs[n // 2]
    gy = ys[n // 2]
    gz = zs[n // 2]

    state = get_robot_state()
    downward = state.end_effector_poses["primary"].quaternion_wxyz

    # Approach from above
    pregrasp_pose = Pose(
        position=(gx, gy, gz + 0.15),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    moved_pregrasp = move_to_pose(pregrasp_pose, tolerance=0.02, max_steps=200)
    report["moved_pregrasp"] = moved_pregrasp.ok

    if moved_pregrasp.ok:
        grasp_pose = Pose(
            position=(gx, gy, gz),
            quaternion_wxyz=downward,
            frame="robot_base",
        )
        moved_grasp = move_to_pose(grasp_pose, tolerance=0.015, max_steps=150)
        report["moved_grasp"] = moved_grasp.ok

        if moved_grasp.ok:
            closed = close_gripper()
            report["closed"] = closed.ok

            # Lift the bottle
            state = get_robot_state()
            ee_pose = state.end_effector_poses["primary"]
            lift_pose = Pose(
                position=(ee_pose.position[0], ee_pose.position[1], ee_pose.position[2] + 0.22),
                quaternion_wxyz=downward,
                frame="robot_base",
            )
            lifted = move_to_pose(lift_pose, tolerance=0.02, max_steps=150)
            report["lifted"] = lifted.ok

            if lifted.ok:
                # 2. Localize the wooden rack
                rack = localize_object("wooden rack", camera_name="agentview")
                if not rack.ok:
                    rack = localize_object("rack", camera_name="agentview")
                report["rack_localized"] = rack.ok

                if rack.ok:
                    r_pts = rack.point_cloud.points
                    r_xs = sorted([float(p[0]) for p in r_pts])
                    r_ys = sorted([float(p[1]) for p in r_pts])
                    r_zs = sorted([float(p[2]) for p in r_pts])
                    rn = len(r_pts)

                    rx = r_xs[rn // 2]
                    ry = r_ys[rn // 2]
                    rz_top = r_zs[int(rn * 0.8)]

                    # Move above the rack
                    above_rack = Pose(
                        position=(rx, ry, rz_top + 0.20),
                        quaternion_wxyz=downward,
                        frame="robot_base",
                    )
                    moved_above = move_to_pose(above_rack, tolerance=0.02, max_steps=200)
                    report["moved_above"] = moved_above.ok

                    if moved_above.ok:
                        # Lower onto the rack
                        place_pose = Pose(
                            position=(rx, ry, rz_top + 0.08),
                            quaternion_wxyz=downward,
                            frame="robot_base",
                        )
                        moved_place = move_to_pose(place_pose, tolerance=0.02, max_steps=150)
                        report["moved_place"] = moved_place.ok

                        open_gripper()

                        # Retreat
                        retreat_pose = Pose(
                            position=(rx, ry, rz_top + 0.25),
                            quaternion_wxyz=downward,
                            frame="robot_base",
                        )
                        move_to_pose(retreat_pose, tolerance=0.03, max_steps=150)
