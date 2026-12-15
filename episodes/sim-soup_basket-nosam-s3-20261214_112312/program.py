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
    return (
        xs[int(n * x_frac)],
        ys[int(n * y_frac)],
        zs[int(n * z_frac)],
    )


def cloud_quantiles(found, x_frac=0.5, y_frac=0.5, z_frac=0.5):
    return point_quantiles(found.point_cloud.points, x_frac, y_frac, z_frac)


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
        gripper_positions=[0.0 for waypoint in trajectory.joint_positions],
    )
    return execute_trajectory(held_trajectory)


# Start task
res = open_gripper()
print("open_gripper:", res.ok, res.error)

soup = find_object(
    (
        "alphabet soup can",
        "alphabet soup",
        "soup can",
        "can of alphabet soup",
        "blue yellow can",
        "can",
    )
)

if soup is not None:
    print("found alphabet soup:", soup.ok)
    soup_center = cloud_quantiles(soup, 0.5, 0.5, 0.5)
    soup_top_z = cloud_quantiles(soup, 0.5, 0.5, 0.95)[2]
    grasp_x = soup_center[0]
    grasp_y = soup_center[1]
    grasp_z = soup_top_z - 0.025

    state = get_robot_state()
    downward = state.end_effector_poses["primary"].quaternion_wxyz
    frame = state.base_frame

    # Pre-grasp approach from above
    approach_pose = Pose((grasp_x, grasp_y, grasp_z + 0.15), downward, frame)
    res = move_to_pose(approach_pose, tolerance=0.025, max_steps=350)
    print("approach:", res.ok, res.error)

    # Descend to grasp height
    descend_pose = Pose((grasp_x, grasp_y, grasp_z), downward, frame)
    res = move_to_pose(descend_pose, tolerance=0.018, max_steps=300)
    print("descend:", res.ok, res.error)

    # Close gripper to grasp
    res = close_gripper()
    print("close_gripper:", res.ok, res.error)

    # Lift in steps
    for lift_h in (0.05, 0.12, 0.22):
        lift_pose = Pose((grasp_x, grasp_y, grasp_z + lift_h), downward, frame)
        res = move_with_closed_gripper(lift_pose)
        print("lift step:", res.ok if res else False, res.error if res else "plan_failed")

    # Localize basket for target placement
    basket = find_object(
        ("wicker basket", "basket with white liner", "basket", "container")
    )

    if basket is not None:
        print("found basket:", basket.ok)
        basket_center = cloud_quantiles(basket, 0.5, 0.5, 0.5)
        basket_top_z = cloud_quantiles(basket, 0.5, 0.5, 0.90)[2]

        place_x = basket_center[0]
        place_y = basket_center[1]
        place_z = basket_top_z + 0.08

        # Move above basket
        above_basket_pose = Pose((place_x, place_y, place_z + 0.18), downward, frame)
        res = move_with_closed_gripper(above_basket_pose)
        print("above basket:", res.ok if res else False, res.error if res else "plan_failed")

        # Lower inside basket
        in_basket_pose = Pose((place_x, place_y, place_z), downward, frame)
        res = move_with_closed_gripper(in_basket_pose)
        print("lower into basket:", res.ok if res else False, res.error if res else "plan_failed")

        # Open gripper to release
        res = open_gripper()
        print("release:", res.ok, res.error)

        # Retreat upward
        curr_pose = get_robot_state().end_effector_poses["primary"]
        retreat_pose = Pose(
            (curr_pose.position[0], curr_pose.position[1], curr_pose.position[2] + 0.15),
            curr_pose.quaternion_wxyz,
            curr_pose.frame,
        )
        res = move_to_pose(retreat_pose, tolerance=0.03, max_steps=300)
        print("retreat:", res.ok, res.error)
    else:
        print("basket not found")
else:
    print("soup not found")
