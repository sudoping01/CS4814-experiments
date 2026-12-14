import math

# Get robot state and frame
state = get_robot_state()
frame = state.base_frame
downward = state.end_effector_poses["primary"].quaternion_wxyz

# Open gripper initially
res = open_gripper()
print("open_gripper:", res.ok, res.error)

# Localize alphabet soup
queries_soup = [
    "alphabet soup can",
    "alphabet soup",
    "soup can",
    "can",
]

soup_obj = None
for q in queries_soup:
    loc = localize_object(q, camera_name="agentview")
    if loc.ok and len(loc.point_cloud.points) >= 10:
        soup_obj = loc
        print(f"found soup with query '{q}'")
        break

if soup_obj is None:
    print("Failed to find alphabet soup")
else:
    pts = soup_obj.point_cloud.points
    xs = sorted([p[0] for p in pts])
    ys = sorted([p[1] for p in pts])
    zs = sorted([p[2] for p in pts])
    n = len(pts)

    soup_x = xs[n // 2]
    soup_y = ys[n // 2]
    max_z = zs[-1]
    grasp_z = max_z - 0.025
    approach_z = max_z + 0.15

    # Move to approach position above the can
    res = move_to_pose(
        Pose((soup_x, soup_y, approach_z), downward, frame),
        tolerance=0.03,
        max_steps=350,
    )
    print("approach_soup:", res.ok, res.error)

    # Descend to grasp position
    res = move_to_pose(
        Pose((soup_x, soup_y, grasp_z), downward, frame),
        tolerance=0.02,
        max_steps=350,
    )
    print("contact_soup:", res.ok, res.error)

    # Close gripper to pick up the can
    res = close_gripper()
    print("close_gripper:", res.ok, res.error)

    # Lift in steps
    for lift in (0.08, 0.16, 0.25):
        res = move_to_pose(
            Pose((soup_x, soup_y, grasp_z + lift), downward, frame),
            tolerance=0.03,
            max_steps=350,
        )
        print("lift_step:", res.ok, res.error)

    # Localize basket
    queries_basket = ["basket", "woven basket", "cloth basket", "container"]
    basket_obj = None
    for q in queries_basket:
        loc = localize_object(q, camera_name="agentview")
        if loc.ok and len(loc.point_cloud.points) >= 10:
            basket_obj = loc
            print(f"found basket with query '{q}'")
            break

    if basket_obj is not None:
        b_pts = basket_obj.point_cloud.points
        b_xs = sorted([p[0] for p in b_pts])
        b_ys = sorted([p[1] for p in b_pts])
        b_zs = sorted([p[2] for p in b_pts])
        b_n = len(b_pts)

        basket_x = b_xs[b_n // 2]
        basket_y = b_ys[b_n // 2]
        basket_top_z = b_zs[-1]

        # Move above basket
        res = move_to_pose(
            Pose((basket_x, basket_y, basket_top_z + 0.20), downward, frame),
            tolerance=0.03,
            max_steps=400,
        )
        print("above_basket:", res.ok, res.error)

        # Lower into basket
        res = move_to_pose(
            Pose((basket_x, basket_y, basket_top_z + 0.08), downward, frame),
            tolerance=0.03,
            max_steps=350,
        )
        print("lower_into_basket:", res.ok, res.error)

        # Open gripper to release the object
        res = open_gripper()
        print("release:", res.ok, res.error)

        # Retreat upward
        res = move_to_pose(
            Pose((basket_x, basket_y, basket_top_z + 0.25), downward, frame),
            tolerance=0.03,
            max_steps=350,
        )
        print("retreat:", res.ok, res.error)
    else:
        print("Failed to find basket")
