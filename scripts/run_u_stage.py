#!/usr/bin/env python3
"""Collect reproducible UR5e MoveIt 2 planning evidence in Gazebo."""

import argparse
import csv
import json
import math
from copy import deepcopy
from pathlib import Path
from statistics import median

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import (
    CollisionObject, Constraints, JointConstraint, MoveItErrorCodes,
    OrientationConstraint, PlanningSceneComponents, PositionConstraint,
    RobotState, RobotTrajectory,
)
from moveit_msgs.srv import (
    ApplyPlanningScene, GetMotionPlan, GetPlannerParams, GetPlanningScene,
    GetPositionFK, GetStateValidity, QueryPlannerInterfaces,
)
from rclpy.action import ActionClient
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py import message_to_ordereddict
from shape_msgs.msg import SolidPrimitive


GROUP = "ur_manipulator"
FRAME = "world"
TOOL = "tool0"
JOINTS = [
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint",
]
BIN_B = [-2.5394589968293775, -1.8281521935821416, -1.2978957619345404,
         -1.5863402852232849, 1.5707964369807978, -0.968662609966626]
U05_BOX = (0.0091, 0.2046, 0.7226)
BOX_ID = "ur5e_u_stage_box"
TEMP_IDS = {BOX_ID, "bin_b_blocker", "bin_b_path_blocker"}
SUCCESS = MoveItErrorCodes.SUCCESS


def xyz(pose):
    return (pose.position.x, pose.position.y, pose.position.z)


def as_state(names, angles):
    state = RobotState(is_diff=True)
    state.joint_state.name = list(names)
    state.joint_state.position = list(angles)
    state.joint_state.velocity = [0.0] * len(names)
    return state


def joint_goal(angles):
    return Constraints(joint_constraints=[
        JointConstraint(joint_name=name, position=angle,
                        tolerance_above=0.001, tolerance_below=0.001, weight=1.0)
        for name, angle in zip(JOINTS, angles)
    ])


def pose_goal(pose, keep_orientation):
    pos = PositionConstraint(link_name=TOOL, weight=1.0)
    pos.header.frame_id = FRAME
    pos.constraint_region.primitives = [
        SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.001])
    ]
    pos.constraint_region.primitive_poses = [pose]
    goal = Constraints(position_constraints=[pos])
    if keep_orientation:
        ori = OrientationConstraint(
            header=pos.header, link_name=TOOL, orientation=pose.orientation,
            absolute_x_axis_tolerance=0.002, absolute_y_axis_tolerance=0.002,
            absolute_z_axis_tolerance=0.002, weight=1.0,
        )
        goal.orientation_constraints = [ori]
    return goal


class Session:
    def __init__(self, node, out):
        self.node = node
        self.out = out
        self.clients = {}
        self.rows = []
        self.owns_box = False
        flags = (PlanningSceneComponents.ROBOT_STATE |
                 PlanningSceneComponents.WORLD_OBJECT_GEOMETRY)
        initial = self.scene(flags)
        self.write("initial_scene", initial)
        self.start = initial.robot_state
        self.ensure_stopped(self.start)
        self.start.is_diff = True
        ids = {obj.id for obj in initial.world.collision_objects}
        if ids & TEMP_IDS:
            raise RuntimeError(f"Remove existing temporary collision objects: {sorted(ids & TEMP_IDS)}")
        if not all(any(part in name for name in ids) for part in ("bin_a", "bin_b", "back_guard")):
            raise RuntimeError(f"Restore the workcell collision scene first. Object IDs: {sorted(ids)}")
        if not set(JOINTS).issubset(self.start.joint_state.name):
            raise RuntimeError("Planning scene does not contain the six UR5e joints.")

    def write(self, label, message):
        path = self.out / f"{label}.json"
        path.write_text(json.dumps(message_to_ordereddict(message), indent=2) + "\n", encoding="utf-8")

    def wait(self, future, seconds, label):
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=seconds)
        if not future.done():
            raise RuntimeError(f"Timeout: {label}")
        return future.result()

    def call(self, service, name, request, timeout=15):
        if name not in self.clients:
            client = self.node.create_client(service, name)
            if not client.wait_for_service(timeout_sec=5):
                raise RuntimeError(f"Service unavailable: {name}")
            self.clients[name] = client
        return self.wait(self.clients[name].call_async(request), timeout, name)

    def scene(self, flags):
        req = GetPlanningScene.Request()
        req.components.components = flags
        return self.call(GetPlanningScene, "/get_planning_scene", req).scene

    @staticmethod
    def ensure_stopped(state):
        if any(abs(velocity) > 0.02 for velocity in state.joint_state.velocity):
            raise RuntimeError("Wait until the simulated arm is stationary.")

    def check(self, state, label=None):
        req = GetStateValidity.Request(robot_state=state, group_name=GROUP)
        reply = self.call(GetStateValidity, "/check_state_validity", req)
        if label:
            self.write(label, reply)
        return reply

    def fk(self, state, links):
        req = GetPositionFK.Request(robot_state=state, fk_link_names=links)
        req.header.frame_id = FRAME
        reply = self.call(GetPositionFK, "/compute_fk", req)
        if reply.error_code.val != SUCCESS or any(p.header.frame_id != FRAME for p in reply.pose_stamped):
            raise RuntimeError(f"FK failed in {FRAME}: {reply.error_code.val}")
        return dict(zip(reply.fk_link_names, (p.pose for p in reply.pose_stamped)))

    def box(self, center=None, size=0.08, tag="box"):
        req = ApplyPlanningScene.Request()
        req.scene.is_diff = req.scene.robot_state.is_diff = True
        obj = CollisionObject(id=BOX_ID)
        obj.header.frame_id = FRAME
        obj.pose.orientation.w = 1.0
        if center is None:
            obj.operation = CollisionObject.REMOVE
        else:
            obj.operation = CollisionObject.ADD
            obj.pose.position.x, obj.pose.position.y, obj.pose.position.z = center
            obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[size] * 3)]
            shape_pose = Pose()
            shape_pose.orientation.w = 1.0
            obj.primitive_poses = [shape_pose]
            self.owns_box = True
        req.scene.world.collision_objects = [obj]
        self.write(f"{tag}_request", req)
        response = self.call(ApplyPlanningScene, "/apply_planning_scene", req)
        if not response.success:
            raise RuntimeError(f"MoveIt rejected scene update: {tag}")
        self.owns_box = center is not None

    def restore_box(self, file):
        obj = json.loads(file.read_text(encoding="utf-8"))["scene"]["world"]["collision_objects"][0]
        # Compare the operation in the same representation used by write().
        add_operation = message_to_ordereddict(CollisionObject(operation=CollisionObject.ADD))["operation"]
        if obj["id"] != BOX_ID or obj["operation"] != add_operation:
            raise RuntimeError("Expected the obstacle request created by the U07 test.")
        p = obj["pose"]["position"]
        self.box((p["x"], p["y"], p["z"]), obj["primitives"][0]["dimensions"][0],
                 "reapply_execution_box")

    def planners(self):
        reply = self.call(QueryPlannerInterfaces, "/query_planner_interface",
                          QueryPlannerInterfaces.Request())
        self.write("planners", reply)
        return {entry.pipeline_id: list(entry.planner_ids) for entry in reply.planner_interfaces}

    def ompl_pair(self):
        ids = self.planners().get("ompl", [])
        chosen = {}
        for name in ids:
            if not name.startswith(f"{GROUP}["):
                continue
            req = GetPlannerParams.Request(
                pipeline_id="ompl", group=GROUP, planner_config=name.split("[", 1)[1][:-1])
            params = self.call(GetPlannerParams, "/get_planner_params", req).params
            planner_type = dict(zip(params.keys, params.values)).get("type")
            if planner_type in {"geometric::RRTConnect", "geometric::RRTstar"}:
                chosen.setdefault(planner_type, name)
        if len(chosen) != 2:
            raise RuntimeError(f"OMPL planner types for {GROUP}: {chosen}. See planners.json.")
        return [chosen["geometric::RRTConnect"], chosen["geometric::RRTstar"]]

    def plan(self, label, goal, pipeline="ompl", planner="", start=None, save_trajectory=True):
        req = GetMotionPlan.Request()
        plan = req.motion_plan_request
        plan.group_name, plan.pipeline_id, plan.planner_id = GROUP, pipeline, planner
        plan.start_state = self.start if start is None else start
        plan.goal_constraints = [goal]
        plan.allowed_planning_time = 5.0
        plan.num_planning_attempts = 1
        plan.max_velocity_scaling_factor = plan.max_acceleration_scaling_factor = 0.1
        self.write(f"{label}_request", req)
        res = self.call(GetMotionPlan, "/plan_kinematic_path", req).motion_plan_response
        self.write(label, res)
        trajectory = res.trajectory.joint_trajectory
        points = trajectory.points
        success = res.error_code.val == SUCCESS and bool(points)
        path_length = sum(math.dist(a.positions, b.positions)
                          for a, b in zip(points, points[1:])) if success else ""
        self.rows.append({
            "case": label, "pipeline": pipeline, "planner_id": planner, "success": success,
            "error_code": res.error_code.val, "points": len(points),
            "planning_s": res.planning_time, "joint_path_length_rad": path_length,
        })
        with (self.out / "results.csv").open("w", newline="", encoding="utf-8") as file:
            writer = csv.DictWriter(file, self.rows[0].keys())
            writer.writeheader()
            writer.writerows(self.rows)
        print(f"{label}: code={res.error_code.val} points={len(points)} "
              f"planning_s={res.planning_time:.4f}", flush=True)
        if success and save_trajectory:
            (self.out / f"{label}.cdr").write_bytes(serialize_message(res.trajectory))
        return res, success

    def execute(self, file):
        if not self.node.count_publishers("/clock"):
            raise RuntimeError("No simulation clock publisher found. Start the Gazebo workcell.")
        trajectory = deserialize_message(file.read_bytes(), RobotTrajectory)
        jt = trajectory.joint_trajectory
        if set(jt.joint_names) != set(JOINTS) or not jt.points:
            raise RuntimeError("Expected a nonempty trajectory for all six UR5e joints.")
        self.assert_execution_start(jt)
        for pt in jt.points:
            if not self.check(as_state(jt.joint_names, pt.positions)).valid:
                raise RuntimeError("A trajectory waypoint fails live collision checking.")
        self.assert_execution_start(jt)
        client = ActionClient(self.node, ExecuteTrajectory, "/execute_trajectory")
        if not client.wait_for_server(timeout_sec=5):
            raise RuntimeError("Action unavailable: /execute_trajectory")
        goal = ExecuteTrajectory.Goal(trajectory=trajectory)
        handle = self.wait(client.send_goal_async(goal), 10, "execution goal request")
        if not handle.accepted:
            raise RuntimeError("MoveIt rejected execution goal.")
        result = self.wait(handle.get_result_async(), 120, "execution result")
        self.write("execution_result", result.result)
        actual = self.scene(PlanningSceneComponents.ROBOT_STATE).robot_state
        self.write("execution_joint_feedback", actual)
        if result.result.error_code.val != SUCCESS:
            raise RuntimeError(f"Execution failed with MoveIt code {result.result.error_code.val}.")
        planned_pose = self.fk(as_state(jt.joint_names, jt.points[-1].positions), [TOOL])[TOOL]
        actual_pose = self.fk(actual, [TOOL])[TOOL]
        print(f"execute_code={result.result.error_code.val} "
              f"tracking_error_mm={1000 * math.dist(xyz(planned_pose), xyz(actual_pose)):.4f}")

    def assert_execution_start(self, trajectory):
        actual = self.scene(PlanningSceneComponents.ROBOT_STATE).robot_state
        self.ensure_stopped(actual)
        angles = dict(zip(actual.joint_state.name, actual.joint_state.position))
        if any(abs(angles[joint] - target) > 0.01
               for joint, target in zip(trajectory.joint_names, trajectory.points[0].positions)):
            raise RuntimeError("Current joints differ from the trajectory start by more than 0.01 rad.")


def box_hits(reply):
    return any(BOX_ID in (c.contact_body_1, c.contact_body_2) for c in reply.contacts)


def unreachable_goal():
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = (2.0, 0.23, 0.48)
    pose.orientation.w = 1.0
    return pose_goal(pose, keep_orientation=False)


def require_start_and_goal(session):
    if not session.check(session.start, "start_validity").valid:
        raise RuntimeError("The frozen start is in collision.")
    if not session.check(as_state(JOINTS, BIN_B), "bin_b_goal_validity").valid:
        raise RuntimeError("The fixed U05 B-box goal is in collision.")


def verify_rejection(result, label):
    if result.error_code.val == SUCCESS or result.trajectory.joint_trajectory.points:
        raise RuntimeError(f"{label}: expected a failed plan with an empty trajectory.")


def run_u05(session):
    require_start_and_goal(session)
    _, ok = session.plan("u05_reachable", joint_goal(BIN_B))
    if not ok:
        raise RuntimeError("Reachable positive control failed.")
    response, _ = session.plan("u05_unreachable", unreachable_goal())
    verify_rejection(response, "U05 unreachable goal")
    session.write("u05_joint_feedback_after", session.scene(PlanningSceneComponents.ROBOT_STATE).robot_state)


def run_u06(session, repeats):
    pair = session.ompl_pair()
    print(f"Planning configurations: {pair}", flush=True)
    goal = joint_goal(BIN_B)
    for scene in ("nominal", "blocker"):
        if scene == "blocker":
            session.box(U05_BOX, tag="u06_blocker")
        require_start_and_goal(session)
        for rep in range(repeats):
            order = (0, 1) if rep % 2 == 0 else (1, 0)
            for i in order:
                name = ("rrtconnect", "rrtstar")[i]
                session.plan(f"u06_{scene}_{rep+1:02}_{name}", goal, planner=pair[i])
        for planner in pair:
            trials = [r for r in session.rows if r["case"].startswith(f"u06_{scene}_")
                      and r["planner_id"] == planner]
            successful = [r for r in trials if r["success"]]
            print(f"{scene} {planner} successes={len(successful)}/{len(trials)}", flush=True)
            if successful:
                print(f"  median_success_plan_s={median(r['planning_s'] for r in successful):.4f} "
                      f"median_joint_path_rad={median(r['joint_path_length_rad'] for r in successful):.4f}")


def probe_obstacle(session, trajectory, link_names, tag, size):
    jt = trajectory.joint_trajectory
    start = as_state(jt.joint_names, jt.points[0].positions)
    end = as_state(jt.joint_names, jt.points[-1].positions)
    for i, fraction in enumerate((0.5, 0.35, 0.65, 0.2, 0.8)):
        point = jt.points[round((len(jt.points) - 1) * fraction)]
        middle = as_state(jt.joint_names, point.positions)
        poses = session.fk(middle, link_names)
        center = tuple(sum(xyz(p)[axis] for p in poses.values()) / len(poses) for axis in range(3))
        name = f"{tag}_{i}"
        session.box(center, size, name)
        mid_result = session.check(middle, f"{name}_mid")
        if (box_hits(mid_result) and session.check(start, f"{name}_start").valid
                and session.check(end, f"{name}_end").valid):
            return session.out / f"{name}_request.json"
    raise RuntimeError(f"No {tag} box blocked a sampled midpoint while leaving endpoints valid.")


def run_u07(session, exhausted):
    require_start_and_goal(session)
    primary, ok = session.plan("u07_primary", joint_goal(BIN_B), save_trajectory=False)
    if not ok:
        raise RuntimeError("Primary baseline failed before adding the obstacle.")
    box_request = probe_obstacle(
        session, primary.trajectory, ["forearm_link", "wrist_1_link"], "u07_blocker", 0.08
    )
    (session.out / "u07_verified_box_request.json").write_bytes(box_request.read_bytes())
    print("u07 primary: sampled trajectory collision confirmed, execution_sent=false", flush=True)
    if exhausted:
        response, _ = session.plan("u07_fallback_unreachable", unreachable_goal(), save_trajectory=False)
        verify_rejection(response, "U07 exhausted fallback")
        return
    # The alternate task is return to a nearby joint pose after the blocked bin approach.
    angles = dict(zip(session.start.joint_state.name, session.start.joint_state.position))
    fallback = [angles[joint] for joint in JOINTS]
    fallback[0] += 0.2
    _, recovered = session.plan("u07_fallback_recovery", joint_goal(fallback))
    if not recovered:
        raise RuntimeError("The one configured fallback could not be planned.")


def run_u08(session, axis, offset):
    pipelines = session.planners()
    pilz = next((name for name, ids in pipelines.items() if "LIN" in ids), None)
    if pilz is None:
        raise RuntimeError("No loaded planning pipeline advertises LIN. See planners.json.")
    if not session.check(session.start, "u08_start_validity").valid:
        raise RuntimeError("The current stationary pose is in collision.")
    initial_pose = session.fk(session.start, [TOOL])[TOOL]
    target = deepcopy(initial_pose)
    setattr(target.position, axis, getattr(target.position, axis) + offset)
    goal = pose_goal(target, keep_orientation=True)
    # LIN requires zero velocity at its initial state.
    start = as_state(session.start.joint_state.name, session.start.joint_state.position)
    clear, ok = session.plan("u08_lin_clear", goal, pipeline=pilz, planner="LIN", start=start)
    if not ok:
        raise RuntimeError("LIN clear control failed. Try a nonsingular stationary pose or a shorter offset.")
    probe_obstacle(session, clear.trajectory, ["wrist_3_link"], "u08_blocker", 0.03)
    response, _ = session.plan(
        "u08_lin_blocked", goal, pipeline=pilz, planner="LIN", start=start, save_trajectory=False
    )
    # Validation can reject a LIN plan while leaving its candidate points in the response.
    if response.error_code.val == SUCCESS:
        raise RuntimeError("U08 blocked LIN returned SUCCESS after the collision probe.")
    print("u08 blocked LIN: rejected, execution_sent=false", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=["u05", "u06", "u07", "u08", "execute", "remove-test-box"])
    parser.add_argument("--out", type=Path, required=True, help="New evidence directory")
    parser.add_argument("--repeats", type=int, default=5)
    parser.add_argument("--exhausted", action="store_true", help="Use an unreachable U07 fallback")
    parser.add_argument("--lin-axis", choices=["x", "y", "z"], default="z")
    parser.add_argument("--lin-offset", type=float, default=0.08, help="Signed metres")
    parser.add_argument("--trajectory", type=Path, help="Saved nominal trajectory for explicit Gazebo execution")
    parser.add_argument("--box-request", type=Path, help="Reapply the verified U07 obstacle for execution")
    args = parser.parse_args()
    if args.repeats < 1 or not math.isfinite(args.lin_offset) or abs(args.lin_offset) < 0.005:
        parser.error("Require positive repeat count and a LIN offset of at least 5 mm.")
    if args.stage == "execute" and args.trajectory is None:
        parser.error("execute requires --trajectory")
    args.out.mkdir(parents=True, exist_ok=False)
    rclpy.init(args=[])
    node = rclpy.create_node("ur5e_u_stage_checks")
    session = None
    try:
        if args.stage == "remove-test-box":
            req = ApplyPlanningScene.Request()
            req.scene.is_diff = req.scene.robot_state.is_diff = True
            req.scene.world.collision_objects = [CollisionObject(id=BOX_ID, operation=CollisionObject.REMOVE)]
            client = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
            if not client.wait_for_service(timeout_sec=5):
                raise RuntimeError("/apply_planning_scene is unavailable")
            future = client.call_async(req)
            rclpy.spin_until_future_complete(node, future, timeout_sec=10)
            if not future.done() or not future.result().success:
                raise RuntimeError("Failed to remove test box.")
            print(f"Removed {BOX_ID}", flush=True)
            return
        session = Session(node, args.out)
        if args.stage == "u05":
            run_u05(session)
        elif args.stage == "u06":
            run_u06(session, args.repeats)
        elif args.stage == "u07":
            run_u07(session, args.exhausted)
        elif args.stage == "u08":
            run_u08(session, args.lin_axis, args.lin_offset)
        else:
            if args.box_request is not None:
                session.restore_box(args.box_request)
            session.execute(args.trajectory)
    finally:
        try:
            if session is not None and session.owns_box:
                session.box(tag="cleanup_remove_box")
        finally:
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
