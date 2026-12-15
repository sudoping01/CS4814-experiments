import math

# Step 1: Open gripper
res_open = open_gripper()
print("open_gripper:", res_open.ok, res_open.error)

# Step 2: Localize the black bowl
bowl_loc = localize_object("black bowl", camera_name="agentview")
if not bowl_loc.ok:
    bowl_loc = localize_object("bowl", camera_name="agentview")
print("localize_bowl:", bowl_loc.ok, bowl_loc.error)

if bowl_loc.ok:
    pts = bowl_loc.point_cloud.points
    xs = sorted([float(p[0]) for p in pts])
    ys = sorted([float(p[1]) for p in pts])
    zs = sorted([float(p[2]) for p in pts])
    n = len(pts)

    bowl_x = xs[n // 2]
    bowl_y = ys[n // 2]
    bowl_top_z = zs[int(n * 0.9)]
    grasp_z = bowl_top_z - 0.025

    state = get_robot_state()
    downward_quat = state.end_effector_poses["primary"].quaternion_wxyz

    # Approach from above
    pregrasp_pose = Pose(
        position=(bowl_x, bowl_y, bowl_top_z + 0.15),
        quaternion_wxyz=downward_quat,
        frame="robot_base",
    )
    res_pregrasp = move_to_pose(pregrasp_pose, tolerance=0.025, max_steps=400)
    print("move_pregrasp:", res_pregrasp.ok, res_pregrasp.error)

    if res_pregrasp.ok:
        grasp_pose = Pose(
            position=(bowl_x, bowl_y, grasp_z),
            quaternion_wxyz=downward_quat,
            frame="robot_base",
        )
        res_grasp = move_to_pose(grasp_pose, tolerance=0.02, max_steps=350)
        print("move_grasp:", res_grasp.ok, res_grasp.error)

        if res_grasp.ok:
            res_close = close_gripper()
            print("close_gripper:", res_close.ok, res_close.error)

            # Lift object step by step
            for lift_i in range(4):
                curr_p = get_robot_state().end_effector_poses["primary"]
                lift_pose = Pose(
                    position=(
                        curr_p.position[0],
                        curr_p.position[1],
                        curr_p.position[2] + 0.05,
                    ),
                    quaternion_wxyz=curr_p.quaternion_wxyz,
                    frame="robot_base",
                )
                res_lift = move_to_pose(lift_pose, tolerance=0.02, max_steps=200)
                print(f"lift_step_{lift_i}:", res_lift.ok, res_lift.error)
                if not res_lift.ok:
                    break

# Step 3: Localize drawer and cabinet
drawer_loc = localize_object("open drawer", camera_name="agentview")
if not drawer_loc.ok:
    drawer_loc = localize_object("bottom drawer", camera_name="agentview")
if not drawer_loc.ok:
    drawer_loc = localize_object("drawer", camera_name="agentview")
print("localize_drawer:", drawer_loc.ok, drawer_loc.error)

cabinet_loc = localize_object("cabinet", camera_name="agentview")
print("localize_cabinet:", cabinet_loc.ok, cabinet_loc.error)

if drawer_loc.ok:
    d_pts = drawer_loc.point_cloud.points
    d_xs = sorted([float(p[0]) for p in d_pts])
    d_ys = sorted([float(p[1]) for p in d_pts])
    d_zs = sorted([float(p[2]) for p in d_pts])
    d_n = len(d_pts)

    place_x = d_xs[d_n // 2]
    place_y = d_ys[d_n // 2]
    drawer_bottom_z = d_zs[0]
    place_z = drawer_bottom_z + 0.08

    state = get_robot_state()
    downward_quat = state.end_effector_poses["primary"].quaternion_wxyz

    # Move above open drawer
    above_drawer = Pose(
        position=(place_x, place_y, place_z + 0.18),
        quaternion_wxyz=downward_quat,
        frame="robot_base",
    )
    res_above = move_to_pose(above_drawer, tolerance=0.03, max_steps=400)
    print("move_above_drawer:", res_above.ok, res_above.error)

    if res_above.ok:
        place_pose = Pose(
            position=(place_x, place_y, place_z),
            quaternion_wxyz=downward_quat,
            frame="robot_base",
        )
        res_place = move_to_pose(place_pose, tolerance=0.025, max_steps=350)
        print("move_place_drawer:", res_place.ok, res_place.error)

        res_rel = open_gripper()
        print("open_gripper_release:", res_rel.ok, res_rel.error)

        curr_p = get_robot_state().end_effector_poses["primary"]
        retract_pose = Pose(
            position=(
                curr_p.position[0],
                curr_p.position[1],
                curr_p.position[2] + 0.15,
            ),
            quaternion_wxyz=curr_p.quaternion_wxyz,
            frame="robot_base",
        )
        res_retract = move_to_pose(retract_pose, tolerance=0.025, max_steps=300)
        print("retract_after_place:", res_retract.ok, res_retract.error)

        # Step 4: Close the drawer by pushing
        # Determine push vector from drawer outer edge towards cabinet
        if cabinet_loc.ok:
            cab_x, cab_y, cab_z = cabinet_loc.geometry.pose.position
        else:
            cab_x, cab_y, cab_z = place_x, d_ys[0], place_z

        drw_x, drw_y = place_x, place_y
        dx = drw_x - cab_x
        dy = drw_y - cab_y

        push_z = drawer_bottom_z + 0.08

        if abs(dy) >= abs(dx):
            # Axis is Y
            if dy > 0:
                start_y = d_ys[-1] + 0.06
                end_y = cab_y + 0.02
            else:
                start_y = d_ys[0] - 0.06
                end_y = cab_y - 0.02
            start_x = drw_x
            end_x = drw_x
        else:
            # Axis is X
            if dx > 0:
                start_x = d_xs[-1] + 0.06
                end_x = cab_x + 0.02
            else:
                start_x = d_xs[0] - 0.06
                end_x = cab_x - 0.02
            start_y = drw_y
            end_y = drw_y

        res_fist = close_gripper()
        print("close_fist_for_push:", res_fist.ok, res_fist.error)

        push_start_above = Pose(
            position=(start_x, start_y, push_z + 0.10),
            quaternion_wxyz=downward_quat,
            frame="robot_base",
        )
        res_pre_push = move_to_pose(
            push_start_above, tolerance=0.03, max_steps=400
        )
        print("move_pre_push:", res_pre_push.ok, res_pre_push.error)

        if res_pre_push.ok:
            push_start = Pose(
                position=(start_x, start_y, push_z),
                quaternion_wxyz=downward_quat,
                frame="robot_base",
            )
            res_at_push = move_to_pose(
                push_start, tolerance=0.025, max_steps=300
            )
            print("move_at_push:", res_at_push.ok, res_at_push.error)

            if res_at_push.ok:
                push_end = Pose(
                    position=(end_x, end_y, push_z),
                    quaternion_wxyz=downward_quat,
                    frame="robot_base",
                )
                res_push = move_to_pose(
                    push_end, tolerance=0.03, max_steps=450
                )
                print("move_push:", res_push.ok, res_push.error)
