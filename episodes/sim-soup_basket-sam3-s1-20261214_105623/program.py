def find_object(queries, camera="agentview"):
    for query in queries:
        found = localize_object(query, camera_name=camera)
        if found is not None and found.ok and len(found.point_cloud.points) >= 15:
            return found
    return None


def move_with_closed_gripper(target_pose):
    plan = plan_motion(target_pose)
    if plan is not None and plan.ok:
        trajectory = plan.trajectory
        held_trajectory = Trajectory(
            joint_positions=trajectory.joint_positions,
            dt_s=trajectory.dt_s,
            joint_names=trajectory.joint_names,
            planner="program_hold",
            collision_aware=trajectory.collision_aware,
            expected_start=trajectory.expected_start,
            arm=trajectory.arm,
            embodiment=trajectory.embodiment,
            gripper_positions=[0.0 for waypoint in trajectory.joint_positions],
        )
        res = execute_trajectory(held_trajectory)
        if res is not None and res.ok:
            return res
    res = move_to_pose(target_pose, tolerance=0.025, max_steps=350)
    close_gripper()
    return res


# 1. Initialize gripper and orientation
res_init = open_gripper()
print("open gripper:", res_init.ok, res_init.error)

state = get_robot_state()
downward = state.end_effector_poses["primary"].quaternion_wxyz
frame = state.base_frame

# 2. Localize alphabet soup
soup = find_object(("alphabet soup can", "alphabet soup", "soup can"))
print("localize soup:", soup is not None)

if soup is not None:
    pts = soup.point_cloud.points
    xs = sorted(float(p[0]) for p in pts)
    ys = sorted(float(p[1]) for p in pts)
    zs = sorted(float(p[2]) for p in pts)
    n = len(pts) - 1

    soup_x = xs[int(n * 0.5)]
    soup_y = ys[int(n * 0.5)]
    soup_z_top = zs[int(n * 0.88)]
    soup_z_mid = zs[int(n * 0.5)]
    grasp_z = max(soup_z_top - 0.025, soup_z_mid)

    # Approach from above
    res_app = move_to_pose(
        Pose((soup_x, soup_y, grasp_z + 0.15), downward, frame),
        tolerance=0.025,
        max_steps=350,
    )
    print("approach:", res_app.ok, res_app.error)

    # Lower to grasp target
    res_con = move_to_pose(
        Pose((soup_x, soup_y, grasp_z), downward, frame),
        tolerance=0.018,
        max_steps=300,
    )
    print("contact:", res_con.ok, res_con.error)

    # Close gripper
    res_close = close_gripper()
    print("close:", res_close.ok, res_close.error)

    # Lift in steps
    for lift_h in (0.06, 0.12, 0.20):
        res_lift = move_with_closed_gripper(
            Pose((soup_x, soup_y, grasp_z + lift_h), downward, frame)
        )
        print("lift step:", res_lift.ok if res_lift is not None else False)

    # Localize basket
    basket = find_object(("basket", "woven basket", "basket container"))
    print("localize basket:", basket is not None)

    if basket is not None:
        b_pts = basket.point_cloud.points
        b_xs = sorted(float(p[0]) for p in b_pts)
        b_ys = sorted(float(p[1]) for p in b_pts)
        b_zs = sorted(float(p[2]) for p in b_pts)
        bn = len(b_pts) - 1

        basket_x = b_xs[int(bn * 0.5)]
        basket_y = b_ys[int(bn * 0.5)]
        basket_z_top = b_zs[int(bn * 0.80)]

        # Move above basket
        res_above = move_with_closed_gripper(
            Pose((basket_x, basket_y, basket_z_top + 0.20), downward, frame)
        )
        print("above basket:", res_above.ok if res_above is not None else False)

        # Lower into basket
        res_low = move_with_closed_gripper(
            Pose((basket_x, basket_y, basket_z_top + 0.05), downward, frame)
        )
        print("lowered:", res_low.ok if res_low is not None else False)

        # Release object
        res_rel = open_gripper()
        print("release:", res_rel.ok, res_rel.error)

        # Retract end-effector
        cur_pos = get_robot_state().end_effector_poses["primary"].position
        res_ret = move_to_pose(
            Pose((cur_pos[0], cur_pos[1], cur_pos[2] + 0.18), downward, frame),
            tolerance=0.03,
            max_steps=300,
        )
        print("retract:", res_ret.ok, res_ret.error)
