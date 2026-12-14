# 1. Localize the microwave door or microwave
door_res = localize_object("microwave door", camera_name="agentview")
print("localize door:", door_res.ok, door_res.error)

if not door_res.ok or len(door_res.point_cloud.points) == 0:
    door_res = localize_object("microwave", camera_name="agentview")
    print("localize microwave:", door_res.ok, door_res.error)

if door_res.ok and len(door_res.point_cloud.points) > 0:
    pts = door_res.point_cloud.points
    xs = sorted([float(p[0]) for p in pts])
    ys = sorted([float(p[1]) for p in pts])
    zs = sorted([float(p[2]) for p in pts])
    
    x_min, x_max = xs[0], xs[-1]
    y_min, y_max = ys[0], ys[-1]
    z_min, z_max = zs[0], zs[-1]
    
    x_mid = (x_min + x_max) / 2.0
    y_mid = (y_min + y_max) / 2.0
    z_mid = (z_min + z_max) / 2.0
else:
    x_min, x_max = 0.50, 0.75
    y_min, y_max = -0.40, -0.10
    z_min, z_max = 0.85, 1.05
    x_mid, y_mid, z_mid = 0.62, -0.25, 0.95

# Get default orientation
state = get_robot_state()
downward = state.end_effector_poses["primary"].quaternion_wxyz

# Close gripper to use as a rigid pushing end-effector
res_close = close_gripper()
print("close gripper:", res_close.ok, res_close.error)

# Approach from above in front of the open door tip
approach_pos = (x_min - 0.12, y_max + 0.05, z_mid + 0.15)
res = move_to_pose(
    Pose(position=approach_pos, quaternion_wxyz=downward, frame="robot_base"),
    tolerance=0.03,
    max_steps=400,
)
print("move approach:", res.ok, res.error)

# Lower to pushing height
lower_pos = (x_min - 0.10, y_max + 0.05, z_mid)
res = move_to_pose(
    Pose(position=lower_pos, quaternion_wxyz=downward, frame="robot_base"),
    tolerance=0.03,
    max_steps=300,
)
print("move lower:", res.ok, res.error)

# Move near outer face of door panel
contact_pos = (x_min - 0.02, y_max - 0.02, z_mid)
res = move_to_pose(
    Pose(position=contact_pos, quaternion_wxyz=downward, frame="robot_base"),
    tolerance=0.03,
    max_steps=300,
)
print("move contact:", res.ok, res.error)

# Push door halfway towards microwave body
push1_pos = (x_mid + 0.05, y_mid, z_mid)
res = move_to_pose(
    Pose(position=push1_pos, quaternion_wxyz=downward, frame="robot_base"),
    tolerance=0.03,
    max_steps=350,
)
print("push sweep 1:", res.ok, res.error)

# Push door fully flush against microwave
push2_pos = (x_max, y_min - 0.03, z_mid)
res = move_to_pose(
    Pose(position=push2_pos, quaternion_wxyz=downward, frame="robot_base"),
    tolerance=0.03,
    max_steps=350,
)
print("push sweep 2:", res.ok, res.error)

# Final push to engage latch
push3_pos = (x_max + 0.03, y_min - 0.05, z_mid)
res = move_to_pose(
    Pose(position=push3_pos, quaternion_wxyz=downward, frame="robot_base"),
    tolerance=0.03,
    max_steps=200,
)
print("push sweep 3:", res.ok, res.error)

# Retreat upward
retreat_pos = (push3_pos[0], push3_pos[1], push3_pos[2] + 0.15)
res = move_to_pose(
    Pose(position=retreat_pos, quaternion_wxyz=downward, frame="robot_base"),
    tolerance=0.03,
    max_steps=300,
)
print("retreat:", res.ok, res.error)
