# Open gripper at start
res = open_gripper()
print("open_gripper:", res.ok, res.error)

# Localize alphabet soup
soup_loc = None
for query in ["alphabet soup", "alphabet soup can", "soup can", "blue can"]:
    loc = localize_object(query, camera_name="agentview")
    if loc.ok and len(loc.point_cloud.points) >= 15:
        soup_loc = loc
        break

print("soup_loc:", soup_loc is not None)

if soup_loc is not None:
    pts = soup_loc.point_cloud.points
    xs = sorted([float(p[0]) for p in pts])
    ys = sorted([float(p[1]) for p in pts])
    zs = sorted([float(p[2]) for p in pts])

    center_x = xs[len(xs) // 2]
    center_y = ys[len(ys) // 2]
    top_z = zs[-1]
    grasp_z = top_z - 0.025

    state = get_robot_state()
    quat = state.end_effector_poses["primary"].quaternion_wxyz
    frame = state.base_frame

    # Approach soup from above
    pre_grasp_pose = Pose((center_x, center_y, top_z + 0.15), quat, frame)
    res = move_to_pose(pre_grasp_pose, tolerance=0.025, max_steps=350)
    print("approach_soup:", res.ok, res.error)

    # Descend to grasp position
    grasp_pose = Pose((center_x, center_y, grasp_z), quat, frame)
    res = move_to_pose(grasp_pose, tolerance=0.015, max_steps=300)
    print("descend_soup:", res.ok, res.error)

    # Close gripper to grasp
    res_close = close_gripper()
    print("close_gripper:", res_close.ok, res_close.error)

    # Lift object
    lift_pose = Pose((center_x, center_y, top_z + 0.20), quat, frame)
    res_lift = move_to_pose(lift_pose, tolerance=0.025, max_steps=350)
    print("lift_soup:", res_lift.ok, res_lift.error)

    # Localize basket
    basket_loc = None
    for query in ["basket", "woven basket", "cloth basket", "container"]:
        loc = localize_object(query, camera_name="agentview")
        if loc.ok and len(loc.point_cloud.points) >= 20:
            basket_loc = loc
            break

    print("basket_loc:", basket_loc is not None)

    if basket_loc is not None:
        b_pts = basket_loc.point_cloud.points
        b_xs = sorted([float(p[0]) for p in b_pts])
        b_ys = sorted([float(p[1]) for p in b_pts])
        b_zs = sorted([float(p[2]) for p in b_pts])

        b_center_x = b_xs[len(b_xs) // 2]
        b_center_y = b_ys[len(b_ys) // 2]
        b_top_z = b_zs[-1]

        # Move above basket
        above_basket = Pose(
            (b_center_x, b_center_y, b_top_z + 0.18), quat, frame
        )
        res = move_to_pose(above_basket, tolerance=0.025, max_steps=400)
        print("above_basket:", res.ok, res.error)

        # Lower into basket opening
        into_basket = Pose(
            (b_center_x, b_center_y, b_top_z + 0.05), quat, frame
        )
        res = move_to_pose(into_basket, tolerance=0.02, max_steps=300)
        print("into_basket:", res.ok, res.error)

        # Release object
        res_open = open_gripper()
        print("open_gripper_release:", res_open.ok, res_open.error)

        # Retract arm
        retract_pose = Pose(
            (b_center_x, b_center_y, b_top_z + 0.25), quat, frame
        )
        res_retract = move_to_pose(
            retract_pose, tolerance=0.025, max_steps=350
        )
        print("retract:", res_retract.ok, res_retract.error)
