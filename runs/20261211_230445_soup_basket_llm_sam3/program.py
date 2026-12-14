# Open gripper before beginning approach
res = open_gripper()
print("open_gripper:", res.ok, getattr(res, "error", None))

# Localize the red milk box
milk_res = localize_object("red milk carton", camera_name="agentview")
if not milk_res.ok:
    milk_res = localize_object("milk box", camera_name="agentview")
print("localize milk:", milk_res.ok, getattr(milk_res, "error", None))

if milk_res.ok:
    pts = milk_res.point_cloud.points
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    zs = [p[2] for p in pts]
    center_x = sum(xs) / len(xs)
    center_y = sum(ys) / len(ys)
    max_z = max(zs)
    min_z = min(zs)
    grasp_z = min_z + (max_z - min_z) * 0.60

    state = get_robot_state()
    down_quat = state.end_effector_poses["primary"].quaternion_wxyz

    # Pre-grasp alignment above object
    pre_grasp = Pose(
        position=[center_x, center_y, max_z + 0.15],
        quaternion_wxyz=down_quat,
        frame="robot_base",
    )
    res = move_to_pose(pre_grasp, tolerance=0.02, max_steps=150)
    print("pre_grasp:", res.ok, getattr(res, "error", None))

    # Move down to grasp pose
    if res.ok:
        grasp_pose = Pose(
            position=[center_x, center_y, grasp_z],
            quaternion_wxyz=down_quat,
            frame="robot_base",
        )
        res = move_to_pose(grasp_pose, tolerance=0.015, max_steps=150)
        print("grasp_pose:", res.ok, getattr(res, "error", None))

    # Close gripper to pick object
    if res.ok:
        res = close_gripper()
        print("close_gripper:", res.ok, getattr(res, "error", None))

    # Lift object
    if res.ok:
        lift_pose = Pose(
            position=[center_x, center_y, max_z + 0.20],
            quaternion_wxyz=down_quat,
            frame="robot_base",
        )
        res = move_to_pose(lift_pose, tolerance=0.02, max_steps=150)
        print("lift:", res.ok, getattr(res, "error", None))

    # Localize basket for placement
    basket_res = localize_object("basket", camera_name="agentview")
    print(
        "localize basket:",
        basket_res.ok,
        getattr(basket_res, "error", None),
    )

    if res.ok and basket_res.ok:
        b_pts = basket_res.point_cloud.points
        b_xs = [p[0] for p in b_pts]
        b_ys = [p[1] for p in b_pts]
        b_zs = [p[2] for p in b_pts]
        b_center_x = sum(b_xs) / len(b_xs)
        b_center_y = sum(b_ys) / len(b_ys)
        b_max_z = max(b_zs)

        # Move above basket
        above_basket = Pose(
            position=[b_center_x, b_center_y, b_max_z + 0.20],
            quaternion_wxyz=down_quat,
            frame="robot_base",
        )
        res = move_to_pose(above_basket, tolerance=0.02, max_steps=150)
        print("move_above_basket:", res.ok, getattr(res, "error", None))

        # Move down to release position
        if res.ok:
            drop_pose = Pose(
                position=[b_center_x, b_center_y, b_max_z + 0.08],
                quaternion_wxyz=down_quat,
                frame="robot_base",
            )
            res = move_to_pose(drop_pose, tolerance=0.02, max_steps=150)
            print("move_drop_pose:", res.ok, getattr(res, "error", None))

        # Release object
        if res.ok:
            res = open_gripper()
            print("open_gripper_release:", res.ok, getattr(res, "error", None))

        # Retreat upward
        retreat_pose = Pose(
            position=[b_center_x, b_center_y, b_max_z + 0.25],
            quaternion_wxyz=down_quat,
            frame="robot_base",
        )
        res = move_to_pose(retreat_pose, tolerance=0.02, max_steps=150)
        print("retreat:", res.ok, getattr(res, "error", None))
