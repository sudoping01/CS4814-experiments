import math

# Step 1: Open gripper
res = open_gripper()
print("open gripper:", res.ok, res.error)

# Step 2: Localize wine bottle
bottle_loc = localize_object("wine bottle", camera_name="agentview")
print("localize wine bottle:", bottle_loc.ok, bottle_loc.error)
if not bottle_loc.ok:
    bottle_loc = localize_object("black bottle", camera_name="agentview")
    print("localize black bottle fallback:", bottle_loc.ok, bottle_loc.error)

# Step 3: Compute bottle grasp target
points = bottle_loc.point_cloud.points
xs = sorted([float(p[0]) for p in points])
ys = sorted([float(p[1]) for p in points])
zs = sorted([float(p[2]) for p in points])
count = len(points)

x_center = xs[count // 2]
y_center = ys[count // 2]
z_max = zs[-1]
z_min = zs[0]
grasp_z = z_max - 0.07

state = get_robot_state()
downward = state.end_effector_poses["primary"].quaternion_wxyz

# Step 4: Move to pre-grasp pose
pre_grasp = Pose(
    position=(x_center, y_center, grasp_z + 0.18),
    quaternion_wxyz=downward,
    frame="robot_base",
)
res = move_to_pose(pre_grasp, tolerance=0.03, max_steps=400)
print("pre_grasp:", res.ok, res.error)

# Step 5: Move to grasp pose
grasp_pose = Pose(
    position=(x_center, y_center, grasp_z),
    quaternion_wxyz=downward,
    frame="robot_base",
)
res = move_to_pose(grasp_pose, tolerance=0.02, max_steps=350)
print("grasp:", res.ok, res.error)

# Step 6: Close gripper
res = close_gripper()
print("close gripper:", res.ok, res.error)

# Step 7: Lift bottle
lift_pose = Pose(
    position=(x_center, y_center, grasp_z + 0.25),
    quaternion_wxyz=downward,
    frame="robot_base",
)
res = move_to_pose(lift_pose, tolerance=0.03, max_steps=400)
print("lift:", res.ok, res.error)

# Step 8: Localize target drawer
drawer_loc = localize_object("drawer", camera_name="agentview")
print("localize drawer:", drawer_loc.ok, drawer_loc.error)
if not drawer_loc.ok:
    drawer_loc = localize_object("top of the drawer", camera_name="agentview")
    print("localize drawer fallback:", drawer_loc.ok, drawer_loc.error)

d_points = drawer_loc.point_cloud.points
d_zs = sorted([float(p[2]) for p in d_points])
d_z_max = d_zs[-1]

# Filter points near top surface of the drawer structure
top_pts = [p for p in d_points if float(p[2]) >= d_z_max - 0.06]
d_x = sum(float(p[0]) for p in top_pts) / len(top_pts)
d_y = sum(float(p[1]) for p in top_pts) / len(top_pts)
d_z = d_z_max

# Step 9: Move above drawer top
above_drawer = Pose(
    position=(d_x, d_y, d_z + 0.28),
    quaternion_wxyz=downward,
    frame="robot_base",
)
res = move_to_pose(above_drawer, tolerance=0.03, max_steps=400)
print("above_drawer:", res.ok, res.error)

# Step 10: Lower to place bottle on top of drawer
# Bottle bottom extends below grasp pose by ~ (grasp_z - z_min)
bottle_offset = max(0.12, grasp_z - z_min)
place_z = d_z + bottle_offset + 0.03

place_pose = Pose(
    position=(d_x, d_y, place_z),
    quaternion_wxyz=downward,
    frame="robot_base",
)
res = move_to_pose(place_pose, tolerance=0.03, max_steps=350)
print("place_pose:", res.ok, res.error)

# Step 11: Release bottle
res = open_gripper()
print("open gripper release:", res.ok, res.error)

# Step 12: Retreat upwards
retreat_pose = Pose(
    position=(d_x, d_y, place_z + 0.20),
    quaternion_wxyz=downward,
    frame="robot_base",
)
res = move_to_pose(retreat_pose, tolerance=0.03, max_steps=350)
print("retreat:", res.ok, res.error)
