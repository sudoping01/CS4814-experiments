import math

# Step 1: Open gripper
res_open = open_gripper()
print("open_gripper:", res_open.ok, res_open.error)

# Step 2: Localize middle drawer handle
target = localize_object("middle drawer handle", camera_name="agentview")
print("localize middle drawer handle:", target.ok, target.error if not target.ok else "")

if not target.ok:
    target = localize_object("middle drawer", camera_name="agentview")
    print("localize middle drawer:", target.ok, target.error if not target.ok else "")

if not target.ok:
    target = localize_object("drawer handle", camera_name="agentview")
    print("localize drawer handle:", target.ok, target.error if not target.ok else "")

if target.ok and len(target.point_cloud.points) > 0:
    pts = target.point_cloud.points
    xs = sorted([float(p[0]) for p in pts])
    ys = sorted([float(p[1]) for p in pts])
    zs = sorted([float(p[2]) for p in pts])
    n = len(pts)
    hx = xs[n // 2]
    hy = ys[n // 2]
    hz = zs[n // 2]
else:
    hx, hy, hz = 0.50, 0.30, 0.25

state = get_robot_state()
downward = state.end_effector_poses["primary"].quaternion_wxyz

# Step 3: Approach pre-grasp position above handle
pregrasp = Pose(
    position=(hx, hy, hz + 0.15),
    quaternion_wxyz=downward,
    frame="robot_base",
)
res_pregrasp = move_to_pose(pregrasp, tolerance=0.03, max_steps=400)
print("move_pregrasp:", res_pregrasp.ok, res_pregrasp.error)

# Step 4: Lower to handle grasp pose
if res_pregrasp.ok:
    grasp_pose = Pose(
        position=(hx, hy, hz),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res_grasp = move_to_pose(grasp_pose, tolerance=0.02, max_steps=350)
    print("move_grasp:", res_grasp.ok, res_grasp.error)
else:
    res_grasp = None

# Step 5: Close gripper
if res_grasp is not None and res_grasp.ok:
    res_close = close_gripper()
    print("close_gripper:", res_close.ok, res_close.error)
else:
    res_close = None

# Step 6: Pull drawer open outward (+X direction)
if res_close is not None and res_close.ok:
    for i in range(5):
        st = get_robot_state()
        ee = st.end_effector_poses["primary"]
        pull_pose = Pose(
            position=(ee.position[0] + 0.04, ee.position[1], ee.position[2]),
            quaternion_wxyz=ee.quaternion_wxyz,
            frame=ee.frame,
        )
        res_pull = move_to_pose(pull_pose, tolerance=0.025, max_steps=200)
        print(f"pull_{i}:", res_pull.ok, res_pull.error)
