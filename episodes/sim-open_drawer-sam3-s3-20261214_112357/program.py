import math

print("starting open middle layer of drawer task")
open_res = open_gripper()
print("open_gripper:", open_res.ok, open_res.error)

target = localize_object("middle drawer handle", camera_name="agentview")
if not target.ok:
    target = localize_object("middle handle", camera_name="agentview")
if not target.ok:
    target = localize_object("drawer handle", camera_name="agentview")
print("localize:", target.ok, target.error if not target.ok else "")

if target.ok:
    pts = target.point_cloud.points
    xs = [float(p[0]) for p in pts]
    ys = [float(p[1]) for p in pts]
    zs = [float(p[2]) for p in pts]
    cx = sum(xs) / len(xs)
    cy = sum(ys) / len(ys)
    cz = sum(zs) / len(zs)

    state = get_robot_state()
    downward = state.end_effector_poses["primary"].quaternion_wxyz

    pregrasp_pose = Pose(
        position=(cx, cy, cz + 0.15),
        quaternion_wxyz=downward,
        frame="robot_base",
    )
    res_pre = move_to_pose(pregrasp_pose, tolerance=0.03, max_steps=400)
    print("move_to_pregrasp:", res_pre.ok, res_pre.error)

    if res_pre.ok:
        grasp_pose = Pose(
            position=(cx, cy, cz),
            quaternion_wxyz=downward,
            frame="robot_base",
        )
        res_grasp = move_to_pose(grasp_pose, tolerance=0.02, max_steps=350)
        print("move_to_grasp:", res_grasp.ok, res_grasp.error)

        if res_grasp.ok:
            res_close = close_gripper()
            print("close_gripper:", res_close.ok, res_close.error)

            curr_pose = get_robot_state().end_effector_poses["primary"]
            pull_pose = Pose(
                position=(curr_pose.position[0], curr_pose.position[1] - 0.22, curr_pose.position[2]),
                quaternion_wxyz=curr_pose.quaternion_wxyz,
                frame="robot_base",
            )
            res_pull = move_to_pose(pull_pose, tolerance=0.03, max_steps=400)
            print("pull_drawer:", res_pull.ok, res_pull.error)

            open_res = open_gripper()
            print("open_gripper_after_pull:", open_res.ok, open_res.error)
