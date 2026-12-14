import math

print("Starting task: Open the middle layer of the drawer")

# 1. Open gripper
res_open = open_gripper()
print("open_gripper:", res_open.ok, res_open.error)

# 2. Localize the middle drawer handle
loc = localize_object("middle drawer handle", camera_name="agentview")
if not loc.ok:
    print("localize 'middle drawer handle' failed, trying 'middle handle'")
    loc = localize_object("middle handle", camera_name="agentview")
if not loc.ok:
    print("localize 'middle handle' failed, trying 'drawer handle'")
    loc = localize_object("drawer handle", camera_name="agentview")

print("localization ok:", loc.ok)

if loc.ok and loc.point_cloud is not None and len(loc.point_cloud.points) > 0:
    points = loc.point_cloud.points
    zs = [p[2] for p in points]
    zs_sorted = sorted(zs)
    n = len(zs_sorted)

    # Isolate middle handle points if multiple handles were segmented
    z_min, z_max = zs_sorted[0], zs_sorted[-1]
    if z_max - z_min > 0.08:
        z_low = zs_sorted[int(n * 0.33)]
        z_high = zs_sorted[int(n * 0.66)]
        mid_points = [p for p in points if z_low <= p[2] <= z_high]
    else:
        mid_points = points

    if len(mid_points) == 0:
        mid_points = points

    hx = sum([p[0] for p in mid_points]) / len(mid_points)
    hy = sum([p[1] for p in mid_points]) / len(mid_points)
    hz = sum([p[2] for p in mid_points]) / len(mid_points)
    print("target handle center:", hx, hy, hz)

    state = get_robot_state()
    downward = state.end_effector_poses["primary"].quaternion_wxyz

    # Approach from above
    pregrasp_pose = Pose(
        position=(hx, hy, hz + 0.15),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res_pre = move_to_pose(pregrasp_pose, tolerance=0.025, max_steps=400)
    print("move_to_pregrasp:", res_pre.ok, res_pre.error)

    if res_pre.ok:
        # Move down to grasp position
        grasp_pose = Pose(
            position=(hx, hy, hz),
            quaternion_wxyz=downward,
            frame="robot_base",
        )
        res_grasp = move_to_pose(grasp_pose, tolerance=0.02, max_steps=350)
        print("move_to_grasp:", res_grasp.ok, res_grasp.error)

        if res_grasp.ok:
            # Close gripper on handle
            res_close = close_gripper()
            print("close_gripper:", res_close.ok, res_close.error)

            # Pull drawer open towards center of workspace (-y direction)
            for step_idx in range(5):
                state = get_robot_state()
                cur_pose = state.end_effector_poses["primary"]
                pull_pose = Pose(
                    position=(
                        cur_pose.position[0],
                        cur_pose.position[1] - 0.05,
                        cur_pose.position[2],
                    ),
                    quaternion_wxyz=cur_pose.quaternion_wxyz,
                    frame="robot_base",
                )
                res_pull = move_to_pose(pull_pose, tolerance=0.02, max_steps=200)
                print("pull step", step_idx, ":", res_pull.ok, res_pull.error)
                if not res_pull.ok:
                    break
