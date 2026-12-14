import math


def find_object(queries, camera="agentview"):
    for query in queries:
        found = localize_object(query, camera_name=camera)
        if found.ok and len(found.point_cloud.points) >= 15:
            return found
    return None


def point_quantiles(points, x_frac=0.5, y_frac=0.5, z_frac=0.5):
    xs = sorted(float(p[0]) for p in points)
    ys = sorted(float(p[1]) for p in points)
    zs = sorted(float(p[2]) for p in points)
    n = len(points) - 1
    return (xs[int(n * x_frac)], ys[int(n * y_frac)], zs[int(n * z_frac)])


def move_with_closed_gripper(target_pose, tolerance=0.025, max_steps=350):
    plan = plan_motion(target_pose)
    if plan.ok:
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
            gripper_positions=[0.0 for wp in trajectory.joint_positions],
        )
        res = execute_trajectory(held_trajectory)
        if res.ok:
            return res
    res = move_to_pose(target_pose, tolerance=tolerance, max_steps=max_steps)
    close_gripper()
    return res


state = get_robot_state()
frame = state.base_frame
downward = state.end_effector_poses["primary"].quaternion_wxyz

res = open_gripper()
print("open_gripper:", res.ok, res.error)

soup = find_object(
    ["alphabet soup", "alphabet soup can", "soup can", "small can"]
)
if soup is not None:
    print("found_soup:", True)
    s_pts = soup.point_cloud.points
    soup_coords = point_quantiles(s_pts, 0.5, 0.5, 0.5)
    soup_x = soup_coords[0]
    soup_y = soup_coords[1]
    soup_top_z = point_quantiles(s_pts, 0.5, 0.5, 0.95)[2]
    grasp_z = soup_top_z - 0.025

    approach_pose = Pose((soup_x, soup_y, grasp_z + 0.15), downward, frame)
    res = move_to_pose(approach_pose, tolerance=0.025, max_steps=350)
    print("approach_soup:", res.ok, res.error)

    grasp_pose = Pose((soup_x, soup_y, grasp_z), downward, frame)
    res = move_to_pose(grasp_pose, tolerance=0.018, max_steps=300)
    print("contact_soup:", res.ok, res.error)

    res = close_gripper()
    print("close_gripper:", res.ok, res.error)

    for lift_h in (0.08, 0.18, 0.25):
        lift_pose = Pose((soup_x, soup_y, grasp_z + lift_h), downward, frame)
        res = move_with_closed_gripper(lift_pose)
        print("lift_step:", res.ok, res.error)
else:
    print("found_soup:", False)

basket = find_object(["basket", "woven basket", "basket container"])
if basket is not None and soup is not None:
    print("found_basket:", True)
    b_pts = basket.point_cloud.points
    basket_coords = point_quantiles(b_pts, 0.5, 0.5, 0.5)
    basket_x = basket_coords[0]
    basket_y = basket_coords[1]
    basket_top_z = point_quantiles(b_pts, 0.5, 0.5, 0.90)[2]

    above_basket_pose = Pose(
        (basket_x, basket_y, basket_top_z + 0.20), downward, frame
    )
    res = move_with_closed_gripper(above_basket_pose)
    print("move_above_basket:", res.ok, res.error)

    lower_basket_pose = Pose(
        (basket_x, basket_y, basket_top_z + 0.06), downward, frame
    )
    res = move_with_closed_gripper(lower_basket_pose)
    print("lower_into_basket:", res.ok, res.error)

    res = open_gripper()
    print("release_soup:", res.ok, res.error)

    retreat_pose = Pose(
        (basket_x, basket_y, basket_top_z + 0.25), downward, frame
    )
    res = move_to_pose(retreat_pose, tolerance=0.03, max_steps=300)
    print("retreat:", res.ok, res.error)
else:
    print("found_basket:", False)
