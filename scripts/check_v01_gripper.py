"""Measure the simulated UR5e gripper opening through joint state feedback."""

import argparse
import csv
import math
import time
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint


JOINTS = ("gripper_left_joint", "gripper_right_joint")
CLOSED_GAP_M = 0.012
TOLERANCE_M = 0.002
GOALS = (("open", 0.034), ("close_empty", 0.0), ("reopen", 0.034))


class GripperCheck(Node):
    def __init__(self):
        super().__init__("v01_gripper_check")
        self.sample_count = 0
        self.positions = None
        self.create_subscription(JointState, "/joint_states", self.record, qos_profile_sensor_data)
        self.client = ActionClient(
            self, FollowJointTrajectory, "/v01_gripper_controller/follow_joint_trajectory"
        )

    def record(self, message):
        by_name = dict(zip(message.name, message.position))
        if all(name in by_name and math.isfinite(by_name[name]) for name in JOINTS):
            self.positions = tuple(by_name[name] for name in JOINTS)
            self.sample_count += 1

    def await_future(self, future):
        rclpy.spin_until_future_complete(self, future, timeout_sec=20.0)
        if not future.done():
            raise RuntimeError("Timed out waiting for the gripper action")
        return future.result()

    def measure(self, position):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(JOINTS)
        point = JointTrajectoryPoint(positions=[position, position])
        point.time_from_start.sec = 2
        goal.trajectory.points.append(point)
        handle = self.await_future(self.client.send_goal_async(goal))
        if not handle.accepted:
            raise RuntimeError("Gripper goal was rejected")
        result = self.await_future(handle.get_result_async())
        if result.status != GoalStatus.STATUS_SUCCEEDED or result.result.error_code != 0:
            raise RuntimeError(f"Gripper action failed with code {result.result.error_code}: {result.result.error_string}")

        previous_count = self.sample_count
        deadline = time.monotonic() + 5.0
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.2)
            if self.sample_count > previous_count:
                left, right = self.positions
                if all(abs(value - position) <= TOLERANCE_M / 2 for value in (left, right)):
                    return left, right, CLOSED_GAP_M + left + right
        raise RuntimeError(f"No fresh joint feedback within tolerance of target {position:.3f} m")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="CSV for measured positions and jaw opening")
    args = parser.parse_args()
    rclpy.init()
    node = GripperCheck()
    try:
        if not node.client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError("Gripper action unavailable. Check that v01_gripper_controller is active.")
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open("x", newline="", encoding="utf-8") as file:
            writer = csv.writer(file)
            writer.writerow(("phase", "target_gap_mm", "measured_gap_mm", "left_mm", "right_mm"))
            for phase, position in GOALS:
                left, right, gap = node.measure(position)
                writer.writerow((phase, f"{1000 * (CLOSED_GAP_M + 2 * position):.1f}",
                                 f"{1000 * gap:.2f}", f"{1000 * left:.2f}", f"{1000 * right:.2f}"))
                file.flush()
                print(f"{phase}: {1000 * gap:.2f} mm", flush=True)
    except (OSError, RuntimeError) as error:
        return parser.exit(1, f"V01 gripper check: {error}\n")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print(f"V01 gripper action and feedback passed: {args.output}")


if __name__ == "__main__":
    main()
