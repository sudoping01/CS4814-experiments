import math


def find_object(queries, camera="agentview"):
    for query in queries:
        found = localize_object(query, camera_name=camera)
        if found.ok and len(found.point_cloud.points) >= 15:
            return found
    return None


def move_with_closed_gripper(target_pose, tolerance=0.025, max_steps=350):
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
        gripper_positions=[0.0 for _ in trajectory.joint_positions],
    )
    return execute_trajectory(held_trajectory)


# Initial setup
res_open = open_gripper()
print("open gripper:", res_open.ok, res_open.error)

state = get_robot_state()
downward = state.end_effector_poses["primary"].quaternion_wxyz
frame = state.base_frame

# Localize target object and destination
soup = find_object(
    ["alphabet soup", "alphabet soup can", "soup can", "yellow blue can", "can"]
)
print("localize alphabet soup:", soup is not None)

basket = find_object(["basket", "woven basket", "white basket", "storage basket"])
print("localize basket:", basket is not None)

if soup is not None and basket is not None:
    points = soup.point_cloud.points
    soup_x = sum(p[0] for p in points) / len(points)
    soup_y = sum(p[1] for p in points) / len(points)
    soup_z_max = max(p[2] for p in points)
    grasp_z = soup_z_max - 0.025

    # 1. Approach above soup
    approach_pose = Pose((soup_x, soup_y, grasp_z + 0.15), downward, frame)
    res = move_to_pose(approach_pose, tolerance=0.025, max_steps=350)
    print("approach soup:", res.ok, res.error)

    # 2. Lower to grasp position
    grasp_pose = Pose((soup_x, soup_y, grasp_z), downward, frame)
    res = move_to_pose(grasp_pose, tolerance=0.018, max_steps=300)
    print("contact soup:", res.ok, res.error)

    # 3. Close gripper
    res_close = close_gripper()
    print("close gripper:", res_close.ok, res_close.error)

    # 4. Lift in steps
    for lift_h in [0.06, 0.12, 0.22]:
        lift_pose = Pose((soup_x, soup_y, grasp_z + lift_h), downward, frame)
        res_lift = move_with_closed_gripper(lift_pose)
        print("lift step:", res_lift.ok if res_lift else False)

    # 5. Move above basket
    b_points = basket.point_cloud.points
    basket_x = sum(p[0] for p in b_points) / len(b_points)
    basket_y = sum(p[1] for p in b_points) / len(b_points)
    basket_z_max = max(p[2] for p in b_points)

    above_basket = Pose((basket_x, basket_y, basket_z_max + 0.18), downward, frame)
    res_above = move_with_closed_gripper(above_basket)
    print("above basket:", res_above.ok if res_above else False)

    # 6. Lower into basket
    lower_basket = Pose((basket_x, basket_y, basket_z_max + 0.08), downward, frame)
    res_lower = move_with_closed_gripper(lower_basket)
    print("lower into basket:", res_lower.ok if res_lower else False)

    # 7. Release object
    res_rel = open_gripper()
    print("release:", res_rel.ok, res_rel.error)

    # 8. Retreat upward
    retreat = Pose((basket_x, basket_y, basket_z_max + 0.25), downward, frame)
    res_ret = move_to_pose(retreat, tolerance=0.03, max_steps=300)
    print("retreat:", res_ret.ok, res_ret.error)
