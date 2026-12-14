import math


def find_object(queries, camera="agentview"):
    for query in queries:
        found = localize_object(query, camera_name=camera)
        if found.ok and len(found.point_cloud.points) >= 15:
            return found
    return None


def get_cloud_stats(pc):
    pts = pc.points
    xs = sorted([p[0] for p in pts])
    ys = sorted([p[1] for p in pts])
    zs = sorted([p[2] for p in pts])
    n = len(pts)
    med_x = xs[n // 2]
    med_y = ys[n // 2]
    top_z = zs[int(n * 0.88)]
    bottom_z = zs[int(n * 0.10)]
    return med_x, med_y, top_z, bottom_z


def move_with_closed_gripper(target_pose):
    plan = plan_motion(target_pose)
    if not plan.ok:
        res = move_to_pose(target_pose, tolerance=0.025, max_steps=350)
        close_gripper()
        return res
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
    close_gripper()
    return res


# Robot setup
state = get_robot_state()
downward_orientation = state.end_effector_poses["primary"].quaternion_wxyz
frame = state.base_frame

# Open gripper initially
res_open = open_gripper()
print("open_gripper:", res_open.ok, res_open.error)

# Localize the alphabet soup can
soup = find_object(
    ["alphabet soup", "alphabet soup can", "can of alphabet soup", "soup can", "can"]
)

if soup is None:
    print("localize_soup: failed")
else:
    sx, sy, sz_top, sz_bot = get_cloud_stats(soup.point_cloud)
    grasp_z = sz_top - 0.025
    print("localized_soup:", True, f"pos=({sx:.3f}, {sy:.3f}, {grasp_z:.3f})")

    # Approach soup from above
    approach_pose = Pose((sx, sy, grasp_z + 0.15), downward_orientation, frame)
    res_app = move_to_pose(approach_pose, tolerance=0.025, max_steps=350)
    print("approach_soup:", res_app.ok, res_app.error)

    # Descend to grasp
    grasp_pose = Pose((sx, sy, grasp_z), downward_orientation, frame)
    res_desc = move_to_pose(grasp_pose, tolerance=0.02, max_steps=300)
    print("descend_soup:", res_desc.ok, res_desc.error)

    # Grasp
    res_close = close_gripper()
    print("grasp_soup:", res_close.ok, res_close.error)

    # Lift in stages
    for lift_h in (0.08, 0.16, 0.22):
        lift_pose = Pose((sx, sy, grasp_z + lift_h), downward_orientation, frame)
        res_lift = move_with_closed_gripper(lift_pose)
        print(f"lift_{lift_h}m:", res_lift.ok if res_lift else False)

    # Localize basket
    basket = find_object(["basket", "woven basket", "basket interior", "white basket"])
    if basket is None:
        print("localize_basket: failed")
    else:
        bx, by, bz_top, bz_bot = get_cloud_stats(basket.point_cloud)
        print("localized_basket:", True, f"pos=({bx:.3f}, {by:.3f}, {bz_top:.3f})")

        # Move high above basket
        above_basket_pose = Pose((bx, by, bz_top + 0.20), downward_orientation, frame)
        res_above = move_with_closed_gripper(above_basket_pose)
        print("above_basket:", res_above.ok if res_above else False)

        # Lower into basket opening
        lower_basket_pose = Pose((bx, by, bz_top + 0.08), downward_orientation, frame)
        res_lower = move_with_closed_gripper(lower_basket_pose)
        print("lower_in_basket:", res_lower.ok if res_lower else False)

        # Release soup
        res_rel = open_gripper()
        print("release_soup:", res_rel.ok, res_rel.error)

        # Retreat upward
        retreat_pose = Pose((bx, by, bz_top + 0.25), downward_orientation, frame)
        res_ret = move_to_pose(retreat_pose, tolerance=0.03, max_steps=300)
        print("retreat:", res_ret.ok, res_ret.error)
