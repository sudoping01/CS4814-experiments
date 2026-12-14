# Close the microwave door by pushing it shut towards the microwave body

state = get_robot_state()
downward = state.end_effector_poses["primary"].quaternion_wxyz

# 1. Close gripper to form a solid pushing end-effector
c_res = close_gripper()
print("close gripper:", c_res.ok, c_res.error if not c_res.ok else "")

# 2. Localize door and microwave
door_res = localize_object("microwave door", camera_name="agentview")
if not door_res.ok:
    door_res = localize_object("door", camera_name="agentview")
print("localize door:", door_res.ok, door_res.error if not door_res.ok else "")

microwave_res = localize_object("microwave", camera_name="agentview")
print("localize microwave:", microwave_res.ok, microwave_res.error if not microwave_res.ok else "")

if door_res.ok:
    pts = door_res.point_cloud.points
    xs = [float(p[0]) for p in pts]
    ys = [float(p[1]) for p in pts]
    zs = [float(p[2]) for p in pts]
    door_x_center = sum(xs) / len(xs)
    door_y_max = max(ys)
    door_y_min = min(ys)
    door_y_center = sum(ys) / len(ys)
    door_z_center = sum(zs) / len(zs)
else:
    door_x_center = 0.55
    door_y_max = 0.08
    door_y_min = -0.08
    door_y_center = 0.0
    door_z_center = 0.95

if microwave_res.ok:
    m_pos = microwave_res.geometry.pose.position
    micro_x = float(m_pos[0])
    micro_y = float(m_pos[1])
    micro_z = float(m_pos[2])
else:
    micro_x = 0.65
    micro_y = -0.20
    micro_z = 0.95

# Define pushing trajectory coordinates
start_x = door_x_center
start_y = max(door_y_max + 0.10, micro_y + 0.25)
start_z = door_z_center

# 3. Move to pre-push position above the start
pre_push = Pose(
    position=(start_x, start_y, start_z + 0.15),
    quaternion_wxyz=downward,
    frame="robot_base",
)
r1 = move_to_pose(pre_push, tolerance=0.03, max_steps=400)
print("move pre_push:", r1.ok, r1.error if not r1.ok else "")

# 4. Lower to push height
push_start = Pose(
    position=(start_x, start_y, start_z),
    quaternion_wxyz=downward,
    frame="robot_base",
)
r2 = move_to_pose(push_start, tolerance=0.025, max_steps=350)
print("move push_start:", r2.ok, r2.error if not r2.ok else "")

# 5. Push waypoint 1: push towards center of open door
w1 = Pose(
    position=(start_x + 0.03, door_y_center, start_z),
    quaternion_wxyz=downward,
    frame="robot_base",
)
r3 = move_to_pose(w1, tolerance=0.03, max_steps=350)
print("push w1:", r3.ok, r3.error if not r3.ok else "")

# 6. Push waypoint 2: push past door frame towards microwave body
target_y = min(door_y_min - 0.05, micro_y + 0.05)
w2 = Pose(
    position=(start_x + 0.08, target_y, start_z),
    quaternion_wxyz=downward,
    frame="robot_base",
)
r4 = move_to_pose(w2, tolerance=0.03, max_steps=350)
print("push w2:", r4.ok, r4.error if not r4.ok else "")

# 7. Push waypoint 3: press firmly to ensure door latches shut
w3 = Pose(
    position=(micro_x, micro_y - 0.05, start_z),
    quaternion_wxyz=downward,
    frame="robot_base",
)
r5 = move_to_pose(w3, tolerance=0.03, max_steps=350)
print("push w3:", r5.ok, r5.error if not r5.ok else "")

# 8. Retreat arm
retreat = Pose(
    position=(micro_x - 0.15, micro_y, start_z + 0.15),
    quaternion_wxyz=downward,
    frame="robot_base",
)
r6 = move_to_pose(retreat, tolerance=0.03, max_steps=300)
print("retreat:", r6.ok, r6.error if not r6.ok else "")
