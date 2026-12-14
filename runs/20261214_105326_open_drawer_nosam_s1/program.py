import math

# Open gripper initially
res = open_gripper()
print("open_gripper:", res.ok, res.error)

# Localize middle layer drawer handle
loc = localize_object("middle drawer handle", camera_name="agentview")
if not loc.ok:
    loc = localize_object("middle layer drawer handle", camera_name="agentview")
if not loc.ok:
    loc = localize_object("middle drawer", camera_name="agentview")
if not loc.ok:
    loc = localize_object("drawer handle", camera_name="agentview")

print("localize middle drawer handle:", loc.ok, loc.error)

if loc.ok:
    pts = loc.point_cloud.points
    xs = sorted([float(p[0]) for p in pts])
    ys = sorted([float(p[1]) for p in pts])
    zs = sorted([float(p[2]) for p in pts])
    n = len(pts)

    target_x = xs[n // 2]
    target_y = ys[n // 2]
    target_z = zs[n // 2]

    state = get_robot_state()
    downward = state.end_effector_poses["primary"].quaternion_wxyz

    # Approach from above
    pregrasp_pose = Pose(
        position=[target_x, target_y, target_z + 0.15],
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res = move_to_pose(pregrasp_pose, tolerance=0.025, max_steps=400)
    print("pregrasp:", res.ok, res.error)

    if res.ok:
        # Lower to handle height
        grasp_pose = Pose(
            position=[target_x, target_y, target_z],
            quaternion_wxyz=downward,
            frame="robot_base",
        )
        res = move_to_pose(grasp_pose, tolerance=0.02, max_steps=350)
        print("grasp_pose:", res.ok, res.error)

    if res.ok:
        # Close gripper on handle
        res = close_gripper()
        print("close_gripper:", res.ok, res.error)

    # Pull drawer open along -y axis incrementally
    if res.ok:
        for dist in [0.06, 0.12, 0.18, 0.24]:
            pull_pose = Pose(
                position=[target_x, target_y - dist, target_z],
                quaternion_wxyz=downward,
                frame="robot_base",
            )
            res = move_to_pose(pull_pose, tolerance=0.025, max_steps=300)
            print("pull", dist, ":", res.ok, res.error)

        # Release handle and retreat
        res = open_gripper()
        print("open_gripper:", res.ok, res.error)

        retreat_pose = Pose(
            position=[target_x, target_y - 0.24, target_z + 0.15],
            quaternion_wxyz=downward,
            frame="robot_base",
        )
        res = move_to_pose(retreat_pose, tolerance=0.03, max_steps=300)
        print("retreat:", res.ok, res.error)
