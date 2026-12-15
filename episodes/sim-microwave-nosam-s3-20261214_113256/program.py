res_close = close_gripper()
print("close_gripper:", res_close.ok, res_close.error)

door_res = localize_object("microwave door", camera_name="agentview")
print("localize_door:", door_res.ok, door_res.error)

micro_res = localize_object("microwave", camera_name="agentview")
print("localize_micro:", micro_res.ok, micro_res.error)

state = get_robot_state()
downward = state.end_effector_poses["primary"].quaternion_wxyz

if door_res.ok:
    pts = door_res.point_cloud.points
    xs = sorted([float(p[0]) for p in pts])
    ys = sorted([float(p[1]) for p in pts])
    zs = sorted([float(p[2]) for p in pts])
    n = len(pts)
    x_min, x_max = xs[0], xs[-1]
    y_min, y_max = ys[0], ys[-1]
    z_min, z_max = zs[0], zs[-1]
    z_mid = zs[n // 2]
else:
    x_min, x_max = 0.55, 0.75
    y_min, y_max = 0.0, 0.3
    z_mid = 0.25
    z_max = 0.35

if micro_res.ok:
    m_pos = micro_res.geometry.pose.position
    m_x, m_y, m_z = float(m_pos[0]), float(m_pos[1]), float(m_pos[2])
else:
    m_x, m_y, m_z = x_max, y_max, z_mid

if y_min < m_y - 0.05:
    start_y = y_min - 0.10
    target_y = m_y + 0.05
else:
    start_y = y_max + 0.10
    target_y = m_y - 0.05

start_x = min(x_min, m_x) - 0.05
target_x = max(x_max, m_x) + 0.02

high_pose = Pose(
    position=(start_x, start_y, z_max + 0.15),
    quaternion_wxyz=downward,
    frame="robot_base",
)
res_high = move_to_pose(high_pose, tolerance=0.03, max_steps=400)
print("move_high:", res_high.ok, res_high.error)

if res_high.ok:
    push_start_pose = Pose(
        position=(start_x, start_y, z_mid),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res_start = move_to_pose(push_start_pose, tolerance=0.02, max_steps=300)
    print("move_push_start:", res_start.ok, res_start.error)
else:
    res_start = res_high

if res_start.ok:
    mid_x = (start_x + target_x) / 2.0
    mid_y = (start_y + target_y) / 2.0
    push_mid_pose = Pose(
        position=(mid_x, mid_y, z_mid),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res_mid = move_to_pose(push_mid_pose, tolerance=0.03, max_steps=350)
    print("move_push_mid:", res_mid.ok, res_mid.error)
else:
    res_mid = res_start

if res_mid.ok:
    push_end_pose = Pose(
        position=(target_x, target_y, z_mid),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res_end = move_to_pose(push_end_pose, tolerance=0.03, max_steps=350)
    print("move_push_end:", res_end.ok, res_end.error)
else:
    res_end = res_mid

if res_end.ok:
    extra_pose = Pose(
        position=(target_x + 0.05, target_y, z_mid),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res_extra = move_to_pose(extra_pose, tolerance=0.03, max_steps=250)
    print("move_push_extra:", res_extra.ok, res_extra.error)
