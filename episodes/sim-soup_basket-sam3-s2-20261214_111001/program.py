def find_object(queries, camera="agentview"):
    for query in queries:
        found = localize_object(query, camera_name=camera)
        if found.ok and len(found.point_cloud.points) >= 10:
            return found
    return None


def point_quantiles(points, x_fraction=0.5, y_fraction=0.5, z_fraction=0.5):
    xs = sorted(float(p[0]) for p in points)
    ys = sorted(float(p[1]) for p in points)
    zs = sorted(float(p[2]) for p in points)
    n = len(points) - 1
    return (xs[int(n * x_fraction)], ys[int(n * y_fraction)], zs[int(n * z_fraction)])


soup = find_object(("alphabet soup", "soup can", "can"))
basket = find_object(("basket", "white basket", "woven basket"))

if soup is None:
    print("find soup:", False, "not found")
else:
    print("find soup:", True, soup.ok)

if basket is None:
    print("find basket:", False, "not found")
else:
    print("find basket:", True, basket.ok)

if soup is not None and basket is not None:
    soup_pts = soup.point_cloud.points
    soup_x, soup_y, soup_z_top = point_quantiles(soup_pts, 0.5, 0.5, 0.85)

    basket_pts = basket.point_cloud.points
    basket_x, basket_y, basket_z_top = point_quantiles(basket_pts, 0.5, 0.5, 0.8)

    state = get_robot_state()
    downward = state.end_effector_poses["primary"].quaternion_wxyz
    frame = state.base_frame

    res = open_gripper()
    print("open_gripper:", res.ok, res.error)

    grasp_z = soup_z_top - 0.025
    approach_pose = Pose((soup_x, soup_y, grasp_z + 0.15), downward, frame)
    res = move_to_pose(approach_pose, tolerance=0.025, max_steps=350)
    print("approach_soup:", res.ok, res.error)

    grasp_pose = Pose((soup_x, soup_y, grasp_z), downward, frame)
    res = move_to_pose(grasp_pose, tolerance=0.02, max_steps=300)
    print("descend_soup:", res.ok, res.error)

    res = close_gripper()
    print("close_gripper:", res.ok, res.error)

    lift_pose = Pose((soup_x, soup_y, grasp_z + 0.20), downward, frame)
    res = move_to_pose(lift_pose, tolerance=0.025, max_steps=350)
    print("lift_soup:", res.ok, res.error)

    above_basket_pose = Pose((basket_x, basket_y, basket_z_top + 0.18), downward, frame)
    res = move_to_pose(above_basket_pose, tolerance=0.025, max_steps=400)
    print("above_basket:", res.ok, res.error)

    place_pose = Pose((basket_x, basket_y, basket_z_top + 0.05), downward, frame)
    res = move_to_pose(place_pose, tolerance=0.02, max_steps=300)
    print("lower_basket:", res.ok, res.error)

    res = open_gripper()
    print("release_soup:", res.ok, res.error)

    retreat_pose = Pose((basket_x, basket_y, basket_z_top + 0.20), downward, frame)
    res = move_to_pose(retreat_pose, tolerance=0.03, max_steps=300)
    print("retreat:", res.ok, res.error)
