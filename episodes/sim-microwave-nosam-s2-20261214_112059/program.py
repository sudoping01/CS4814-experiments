# Close gripper to push effectively without snagging
res_close = close_gripper()
print("close gripper:", res_close.ok, res_close.error)

# Localize microwave door
door_res = localize_object("microwave door", camera_name="agentview")
if not door_res.ok:
    door_res = localize_object("microwave", camera_name="agentview")

print("localize door:", door_res.ok, door_res.error)

if door_res.ok:
    pts = door_res.point_cloud.points
    xs = [float(p[0]) for p in pts]
    ys = [float(p[1]) for p in pts]
    zs = [float(p[2]) for p in pts]

    min_x, max_x = min(xs), max(xs)
    min_y, max_y = min(ys), max(ys)
    min_z, max_z = min(zs), max(zs)

    cx = (min_x + max_x) / 2.0
    cy = (min_y + max_y) / 2.0
    cz = (min_z + max_z) / 2.0

    state = get_robot_state()
    downward = state.end_effector_poses["primary"].quaternion_wxyz

    # Position end-effector to the left and slightly in front of open door
    pre_push = Pose(
        position=(min_x - 0.08, max_y + 0.12, cz),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res_pre = move_to_pose(pre_push, tolerance=0.03, max_steps=350)
    print("move pre_push:", res_pre.ok, res_pre.error)

    # Approach contact position at door outer edge
    contact = Pose(
        position=(min_x - 0.02, max_y + 0.03, cz),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res_contact = move_to_pose(contact, tolerance=0.03, max_steps=300)
    print("move contact:", res_contact.ok, res_contact.error)

    # Sweep/push through middle pose
    push1 = Pose(
        position=(cx, cy, cz),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res_push1 = move_to_pose(push1, tolerance=0.03, max_steps=300)
    print("move push1:", res_push1.ok, res_push1.error)

    # Push door towards microwave frame to close it
    push2 = Pose(
        position=(max_x + 0.05, min_y - 0.08, cz),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res_push2 = move_to_pose(push2, tolerance=0.03, max_steps=350)
    print("move push2:", res_push2.ok, res_push2.error)

    # Final press to latch door shut
    push3 = Pose(
        position=(max_x + 0.08, min_y - 0.15, cz),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res_push3 = move_to_pose(push3, tolerance=0.03, max_steps=300)
    print("move push3:", res_push3.ok, res_push3.error)
