import math


def find_object(queries, camera="agentview"):
    for query in queries:
        found = localize_object(query, camera_name=camera)
        if found.ok and len(found.point_cloud.points) >= 20:
            return found
    return None


def point_quantiles(points, x_fraction=0.5, y_fraction=0.5, z_fraction=0.5):
    xs = sorted(float(p[0]) for p in points)
    ys = sorted(float(p[1]) for p in points)
    zs = sorted(float(p[2]) for p in points)
    last = len(points) - 1
    return (
        xs[int(last * x_fraction)],
        ys[int(last * y_fraction)],
        zs[int(last * z_fraction)],
    )


def cloud_quantiles(found, x_fraction=0.5, y_fraction=0.5, z_fraction=0.5):
    return point_quantiles(
        found.point_cloud.points, x_fraction, y_fraction, z_fraction
    )


def move_with_closed_gripper(target_pose):
    plan = plan_motion(target_pose)
    if not plan.ok:
        return move_to_pose(target_pose, tolerance=0.025, max_steps=350)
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
        gripper_positions=[0.0 for step in trajectory.joint_positions],
    )
    return execute_trajectory(held_trajectory)


# Initial setup
res = open_gripper()
print("open initial:", res.ok, res.error)

state = get_robot_state()
downward = state.end_effector_poses["primary"].quaternion_wxyz
frame = state.base_frame

# Localize the alphabet soup
soup = find_object(["alphabet soup", "alphabet soup can", "soup can", "can"])
print("localize soup:", soup is not None)

if soup is not None:
    soup_x, soup_y, soup_z_top = cloud_quantiles(soup, 0.5, 0.5, 0.95)
    grasp_z = soup_z_top - 0.025

    # Approach from above
    approach_pose = Pose((soup_x, soup_y, soup_z_top + 0.15), downward, frame)
    res = move_to_pose(approach_pose, tolerance=0.025, max_steps=350)
    print("approach soup:", res.ok, res.error)

    # Lower to grasp
    grasp_pose = Pose((soup_x, soup_y, grasp_z), downward, frame)
    res = move_to_pose(grasp_pose, tolerance=0.015, max_steps=300)
    print("descend soup:", res.ok, res.error)

    # Close gripper
    res = close_gripper()
    print("close gripper:", res.ok, res.error)

    # Lift incrementally
    for lift_offset in (0.06, 0.12, 0.20):
        lift_pose = Pose(
            (soup_x, soup_y, soup_z_top + lift_offset), downward, frame
        )
        res = move_with_closed_gripper(lift_pose)
        print("lift step:", res.ok if res else False)

# Localize basket
basket = find_object(["basket", "woven basket", "cloth basket"])
print("localize basket:", basket is not None)

if basket is not None:
    basket_x, basket_y, basket_z_top = cloud_quantiles(basket, 0.5, 0.5, 0.85)

    # Move above basket
    above_basket_pose = Pose(
        (basket_x, basket_y, basket_z_top + 0.20), downward, frame
    )
    res = move_with_closed_gripper(above_basket_pose)
    print("above basket:", res.ok if res else False)

    # Lower into basket rim
    place_pose = Pose(
        (basket_x, basket_y, basket_z_top + 0.06), downward, frame
    )
    res = move_with_closed_gripper(place_pose)
    print("lower to basket:", res.ok if res else False)

    # Open gripper to release
    res = open_gripper()
    print("release:", res.ok, res.error)

    # Retreat upward
    retreat_pose = Pose(
        (basket_x, basket_y, basket_z_top + 0.25), downward, frame
    )
    res = move_to_pose(retreat_pose, tolerance=0.03, max_steps=300)
    print("retreat:", res.ok, res.error)
