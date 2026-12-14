import math


def move_with_closed_gripper(target_pose):
    plan = plan_motion(target_pose)
    if not plan.ok:
        return None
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
    return execute_trajectory(held_trajectory)


def find_object(queries, camera="agentview"):
    for query in queries:
        found = localize_object(query, camera_name=camera)
        if found.ok and len(found.point_cloud.points) >= 15:
            return found
    return None


state = get_robot_state()
frame = state.base_frame
downward = state.end_effector_poses["primary"].quaternion_wxyz

res_open = open_gripper()
print("open_gripper:", res_open.ok, res_open.error)

soup = find_object(
    ["alphabet soup", "alphabet soup can", "yellow and blue can", "soup can", "can"]
)
basket = find_object(["basket", "woven basket", "wicker basket", "container"])

print("soup_found:", soup is not None)
print("basket_found:", basket is not None)

if soup is not None and basket is not None:
    soup_pts = soup.point_cloud.points
    s_xs = sorted(float(p[0]) for p in soup_pts)
    s_ys = sorted(float(p[1]) for p in soup_pts)
    s_zs = sorted(float(p[2]) for p in soup_pts)

    soup_x = s_xs[len(s_xs) // 2]
    soup_y = s_ys[len(s_ys) // 2]
    soup_z_top = s_zs[int(len(s_zs) * 0.92)]
    soup_z_grasp = soup_z_top - 0.025

    # Approach
    pre_grasp_pose = Pose((soup_x, soup_y, soup_z_grasp + 0.15), downward, frame)
    res_app = move_to_pose(pre_grasp_pose, tolerance=0.025, max_steps=350)
    print("approach:", res_app.ok, res_app.error)

    # Grasp position
    grasp_pose = Pose((soup_x, soup_y, soup_z_grasp), downward, frame)
    res_grasp = move_to_pose(grasp_pose, tolerance=0.018, max_steps=300)
    print("move_to_grasp:", res_grasp.ok, res_grasp.error)

    # Close gripper
    res_close = close_gripper()
    print("close_gripper:", res_close.ok, res_close.error)

    # Lift
    for lift in (0.08, 0.16, 0.25):
        lift_pose = Pose((soup_x, soup_y, soup_z_grasp + lift), downward, frame)
        res_lift = move_with_closed_gripper(lift_pose)
        if res_lift is None or not res_lift.ok:
            res_lift = move_to_pose(lift_pose, tolerance=0.025, max_steps=300)
        print("lift:", res_lift.ok if res_lift else False)

    # Basket target
    b_pts = basket.point_cloud.points
    b_xs = sorted(float(p[0]) for p in b_pts)
    b_ys = sorted(float(p[1]) for p in b_pts)
    b_zs = sorted(float(p[2]) for p in b_pts)

    basket_x = b_xs[len(b_xs) // 2]
    basket_y = b_ys[len(b_ys) // 2]
    basket_z_top = b_zs[int(len(b_zs) * 0.85)]

    # Pre-drop pose above basket
    pre_drop_pose = Pose((basket_x, basket_y, basket_z_top + 0.20), downward, frame)
    res_above = move_with_closed_gripper(pre_drop_pose)
    if res_above is None or not res_above.ok:
        res_above = move_to_pose(pre_drop_pose, tolerance=0.025, max_steps=350)
    print("move_above_basket:", res_above.ok if res_above else False)

    # Drop pose
    drop_pose = Pose((basket_x, basket_y, basket_z_top + 0.08), downward, frame)
    res_drop = move_with_closed_gripper(drop_pose)
    if res_drop is None or not res_drop.ok:
        res_drop = move_to_pose(drop_pose, tolerance=0.025, max_steps=300)
    print("move_to_drop:", res_drop.ok if res_drop else False)

    # Open gripper
    res_release = open_gripper()
    print("open_gripper:", res_release.ok, res_release.error)

    # Retreat
    retreat_pose = Pose((basket_x, basket_y, basket_z_top + 0.25), downward, frame)
    res_retreat = move_to_pose(retreat_pose, tolerance=0.03, max_steps=300)
    print("retreat:", res_retreat.ok, res_retreat.error)
