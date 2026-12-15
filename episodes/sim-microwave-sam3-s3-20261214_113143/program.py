import math

print("Starting task: close the microwave")

# Close the gripper to form a firm surface for pushing
res_close = close_gripper()
print("close_gripper:", res_close.ok, res_close.error)

# Localize microwave door and microwave body
door_loc = localize_object("microwave door", camera_name="agentview")
print("localize_door:", door_loc.ok, door_loc.error)

mw_loc = localize_object("microwave", camera_name="agentview")
print("localize_mw:", mw_loc.ok, mw_loc.error)

target_loc = door_loc if door_loc.ok else mw_loc

if target_loc.ok:
    pts = target_loc.point_cloud.points
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    zs = [p[2] for p in pts]

    min_x, max_x = min(xs), max(xs)
    min_y, max_y = min(ys), max(ys)
    min_z, max_z = min(zs), max(zs)
    mid_z = min_z + 0.4 * (max_z - min_z)

    if mw_loc.ok:
        mw_pts = mw_loc.point_cloud.points
        mw_y_center = sum(p[1] for p in mw_pts) / len(mw_pts)
    else:
        mw_y_center = (min_y + max_y) / 2.0

    door_y_center = (min_y + max_y) / 2.0
    if mw_y_center > door_y_center:
        start_y = min_y - 0.08
        end_y = mw_y_center + 0.05
    else:
        start_y = max_y + 0.08
        end_y = mw_y_center - 0.05

    start_x = max_x + 0.05
    end_x = min_x

    state = get_robot_state()
    downward = state.end_effector_poses["primary"].quaternion_wxyz

    # Step 1: Pre-push pose above start position
    pre_push = Pose(
        position=(start_x, start_y, mid_z + 0.15),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res_pre = move_to_pose(pre_push, tolerance=0.03, max_steps=400)
    print("move_pre_push:", res_pre.ok, res_pre.error)

    if res_pre.ok:
        # Step 2: Lower to door height
        at_push = Pose(
            position=(start_x, start_y, mid_z),
            quaternion_wxyz=downward,
            frame="robot_base",
        )
        res_at = move_to_pose(at_push, tolerance=0.025, max_steps=300)
        print("move_at_push:", res_at.ok, res_at.error)

        if res_at.ok:
            # Step 3: Mid-push waypoint towards microwave
            mid_push = Pose(
                position=((start_x + end_x) / 2.0, (start_y + end_y) / 2.0, mid_z),
                quaternion_wxyz=downward,
                frame="robot_base",
            )
            res_mid = move_to_pose(mid_push, tolerance=0.03, max_steps=350)
            print("move_mid_push:", res_mid.ok, res_mid.error)

            # Step 4: Final push to close the door completely
            final_push = Pose(
                position=(end_x, end_y, mid_z),
                quaternion_wxyz=downward,
                frame="robot_base",
            )
            res_final = move_to_pose(final_push, tolerance=0.03, max_steps=350)
            print("move_final_push:", res_final.ok, res_final.error)

            # Step 5: Retreat away from microwave
            retreat = Pose(
                position=(end_x - 0.10, end_y, mid_z + 0.10),
                quaternion_wxyz=downward,
                frame="robot_base",
            )
            res_ret = move_to_pose(retreat, tolerance=0.03, max_steps=300)
            print("move_retreat:", res_ret.ok, res_ret.error)
