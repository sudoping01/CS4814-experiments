import math

# Step 1: Open gripper
res = open_gripper()
print("open_gripper:", res.ok, res.error)

# Step 2: Localize the wine bottle
loc_bottle = localize_object("wine bottle", camera_name="agentview")
if not loc_bottle.ok:
    loc_bottle = localize_object("bottle", camera_name="agentview")
print("localize_bottle:", loc_bottle.ok, loc_bottle.error)

if loc_bottle.ok:
    pts = loc_bottle.point_cloud.points
    xs = sorted([float(p[0]) for p in pts])
    ys = sorted([float(p[1]) for p in pts])
    zs = sorted([float(p[2]) for p in pts])
    n = len(pts)

    z_max = zs[-1]
    z_min = zs[0]
    height = z_max - z_min

    grasp_x = xs[n // 2]
    grasp_y = ys[n // 2]
    grasp_z = z_max - min(0.08, height * 0.3)

    downward_quat = [0.0, 1.0, 0.0, 0.0]

    # Pre-grasp approach
    pregrasp_pose = Pose(
        position=[grasp_x, grasp_y, grasp_z + 0.18],
        quaternion_wxyz=downward_quat,
        frame="robot_base",
    )
    res_pre = move_to_pose(pregrasp_pose, tolerance=0.03, max_steps=400)
    print("pregrasp:", res_pre.ok, res_pre.error)

    # Move to grasp pose
    grasp_pose = Pose(
        position=[grasp_x, grasp_y, grasp_z],
        quaternion_wxyz=downward_quat,
        frame="robot_base",
    )
    res_grasp = move_to_pose(grasp_pose, tolerance=0.02, max_steps=350)
    print("grasp:", res_grasp.ok, res_grasp.error)

    # Close gripper
    res_close = close_gripper()
    print("close_gripper:", res_close.ok, res_close.error)

    # Lift in short steps
    for i in range(4):
        state = get_robot_state()
        cur_p = state.end_effector_poses["primary"]
        lift_p = Pose(
            position=[cur_p.position[0], cur_p.position[1], cur_p.position[2] + 0.06],
            quaternion_wxyz=cur_p.quaternion_wxyz,
            frame="robot_base",
        )
        res_lift = move_to_pose(lift_p, tolerance=0.02, max_steps=200)
        print(f"lift_{i}:", res_lift.ok, res_lift.error)
        if not res_lift.ok:
            break

# Step 3: Localize the rack
loc_rack = localize_object("wooden rack", camera_name="agentview")
if not loc_rack.ok:
    loc_rack = localize_object("rack", camera_name="agentview")
print("localize_rack:", loc_rack.ok, loc_rack.error)

if loc_rack.ok:
    r_pts = loc_rack.point_cloud.points
    r_xs = sorted([float(p[0]) for p in r_pts])
    r_ys = sorted([float(p[1]) for p in r_pts])
    r_zs = sorted([float(p[2]) for p in r_pts])
    r_n = len(r_pts)

    rack_x = r_xs[r_n // 2]
    rack_y = r_ys[r_n // 2]
    rack_top_z = r_zs[-1]

    place_z = rack_top_z + 0.12

    state = get_robot_state()
    cur_pose = state.end_effector_poses["primary"]

    # Move high above the rack
    above_rack = Pose(
        position=[rack_x, rack_y, max(cur_pose.position[2], place_z + 0.15)],
        quaternion_wxyz=cur_pose.quaternion_wxyz,
        frame="robot_base",
    )
    res_above = move_to_pose(above_rack, tolerance=0.03, max_steps=400)
    print("move_above_rack:", res_above.ok, res_above.error)

    # Lower to place position
    place_pose = Pose(
        position=[rack_x, rack_y, place_z],
        quaternion_wxyz=cur_pose.quaternion_wxyz,
        frame="robot_base",
    )
    res_place = move_to_pose(place_pose, tolerance=0.03, max_steps=350)
    print("move_to_place:", res_place.ok, res_place.error)

    # Open gripper to release bottle
    res_release = open_gripper()
    print("open_gripper:", res_release.ok, res_release.error)

    # Retreat upward
    retreat_pose = Pose(
        position=[rack_x, rack_y, place_z + 0.18],
        quaternion_wxyz=cur_pose.quaternion_wxyz,
        frame="robot_base",
    )
    res_retreat = move_to_pose(retreat_pose, tolerance=0.03, max_steps=300)
    print("retreat:", res_retreat.ok, res_retreat.error)
