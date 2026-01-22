#!/usr/bin/env python3
import math
from dataclasses import dataclass
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from geometry_msgs.msg import PoseStamped
from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from moveit_msgs.msg import (
    MotionPlanRequest,
    Constraints,
    PositionConstraint,
    OrientationConstraint,
    BoundingVolume,
)
from shape_msgs.msg import SolidPrimitive


def make_box_primitive(x: float, y: float, z: float) -> SolidPrimitive:
    p = SolidPrimitive()
    p.type = SolidPrimitive.BOX
    p.dimensions = [float(x), float(y), float(z)]
    return p


def constraints_from_pose(
    pose: PoseStamped,
    link_name: str,
    base_frame: str,
    pos_tol: float = 0.01,
    ang_tol_rad: float = math.radians(5.0),
) -> Constraints:
    c = Constraints()
    c.name = "ee_pose_goal"

    pc = PositionConstraint()
    pc.header.frame_id = base_frame
    pc.link_name = link_name

    bv = BoundingVolume()
    bv.primitives.append(make_box_primitive(pos_tol * 2, pos_tol * 2, pos_tol * 2))
    bv.primitive_poses.append(pose.pose)
    pc.constraint_region = bv
    pc.weight = 1.0

    oc = OrientationConstraint()
    oc.header.frame_id = base_frame
    oc.link_name = link_name
    oc.orientation = pose.pose.orientation
    oc.absolute_x_axis_tolerance = ang_tol_rad
    oc.absolute_y_axis_tolerance = ang_tol_rad
    oc.absolute_z_axis_tolerance = ang_tol_rad
    oc.weight = 1.0

    c.position_constraints.append(pc)
    c.orientation_constraints.append(oc)
    return c


@dataclass
class PendingGoal:
    pose: PoseStamped


class PosePlanExecute(Node):
    """
    Subscribe: /goal_pose (PoseStamped)
    Plan:      /move_group (MoveGroup action)
    Execute:   /execute_trajectory (ExecuteTrajectory action)
    """

    def __init__(self):
        super().__init__("fr3_pose_plan_execute")

        # Change these defaults to match your MoveIt config
        self.group_name = self.declare_parameter("group_name", "fr3_arm").value
        self.ee_link = self.declare_parameter("ee_link", "fr3_hand").value
        self.base_frame = self.declare_parameter("base_frame", "world").value

        self._busy = False
        self._pending: Optional[PendingGoal] = None

        self.movegroup_client = ActionClient(self, MoveGroup, "/move_action")
        self.exec_client = ActionClient(self, ExecuteTrajectory, "/execute_trajectory")

        self.pose_sub = self.create_subscription(PoseStamped, "/goal_pose", self.on_goal_pose, 10)

        self.get_logger().info(
            "Ready. Publish PoseStamped to /goal_pose.\n"
            f"Params: group_name={self.group_name}, ee_link={self.ee_link}, base_frame={self.base_frame}"
        )

    def on_goal_pose(self, pose: PoseStamped):
        # If a plan is in progress, keep only the latest goal
        if self._busy:
            self._pending = PendingGoal(pose=pose)
            self.get_logger().warn("Busy planning/executing. Replacing pending goal with the latest /goal_pose.")
            return

        self._busy = True
        self._pending = None
        self._send_move_group_goal(pose)

    def _send_move_group_goal(self, pose: PoseStamped):
        if not self.movegroup_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("MoveGroup action server /move_group not available.")
            self._finish_and_maybe_process_pending()
            return

        req = MotionPlanRequest()
        req.group_name = self.group_name
        req.num_planning_attempts = 5
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = 0.2
        req.max_acceleration_scaling_factor = 0.2

        req.goal_constraints.append(
            constraints_from_pose(
                pose=pose,
                link_name=self.ee_link,
                base_frame=self.base_frame,
                pos_tol=0.01,
                ang_tol_rad=math.radians(5.0),
            )
        )

        goal = MoveGroup.Goal()
        goal.request = req
        goal.planning_options.plan_only = False
        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 2

        self.get_logger().info("Sending planning request to /move_group ...")
        send_future = self.movegroup_client.send_goal_async(goal)
        send_future.add_done_callback(self._on_movegroup_goal_response)

    def _on_movegroup_goal_response(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("MoveGroup goal was rejected.")
            self._finish_and_maybe_process_pending()
            return

        self.get_logger().info("MoveGroup goal accepted. Waiting for result...")
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_movegroup_result)

    def _on_movegroup_result(self, future):
        res = future.result().result

        if res.error_code.val != res.error_code.SUCCESS:
            self.get_logger().error(f"Planning failed. MoveIt error code: {res.error_code.val}")
            self._finish_and_maybe_process_pending()
            return

        traj = res.planned_trajectory
        if not traj.joint_trajectory.points:
            self.get_logger().error("Received an empty planned trajectory.")
            self._finish_and_maybe_process_pending()
            return

        self.get_logger().info(
            f"Planned trajectory has {len(traj.joint_trajectory.points)} points. Executing via /execute_trajectory..."
        )
        self._execute_trajectory(traj)

    def _execute_trajectory(self, robot_traj):
        if not self.exec_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("ExecuteTrajectory action server /execute_trajectory not available.")
            self._finish_and_maybe_process_pending()
            return

        goal = ExecuteTrajectory.Goal()
        goal.trajectory = robot_traj

        send_future = self.exec_client.send_goal_async(goal)
        send_future.add_done_callback(self._on_exec_goal_response)

    def _on_exec_goal_response(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("ExecuteTrajectory goal was rejected.")
            self._finish_and_maybe_process_pending()
            return

        self.get_logger().info("ExecuteTrajectory accepted. Waiting for execution result...")
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_exec_result)

    def _on_exec_result(self, future):
        res = future.result().result
        if res.error_code.val != res.error_code.SUCCESS:
            self.get_logger().error(f"Execution failed. Error code: {res.error_code.val}")
        else:
            self.get_logger().info("Execution succeeded.")

        self._finish_and_maybe_process_pending()

    def _finish_and_maybe_process_pending(self):
        self._busy = False
        if self._pending is not None:
            pending_pose = self._pending.pose
            self._pending = None
            self.get_logger().info("Processing pending goal pose...")
            self.on_goal_pose(pending_pose)


def main():
    rclpy.init()
    node = PosePlanExecute()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
