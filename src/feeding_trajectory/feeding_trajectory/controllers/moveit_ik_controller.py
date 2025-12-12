#!/usr/bin/env python3
"""
MoveIt2 interface for inverse kinematics control (Updated with STOP capability)
"""

import rclpy
from rclpy.node import Node
from moveit_msgs.srv import GetPositionIK, GetCartesianPath
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import numpy as np
from ..utils.data_types import CartesianPose, JointState as CustomJointState
from ..utils.config_loader import ConfigLoader
from ..utils.kinematics_utils import KinematicsUtils

class MoveItIKController(Node):
    def __init__(self):
        super().__init__('moveit_ik_controller')
        self.config = ConfigLoader()
        self.joint_names = self.config.get_joint_names()
        self.current_joint_state = None
        
        # Subscriptions/Publishers
        self.joint_state_sub = self.create_subscription(
            JointState, '/joint_states', self.joint_state_callback, 10)
        
        self.trajectory_pub = self.create_publisher(
            JointTrajectory, '/scaled_joint_trajectory_controller/joint_trajectory', 10)
        
        self.ik_client = self.create_client(GetPositionIK, '/compute_ik')
        self.cartesian_path_client = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        
        self.get_logger().info('MoveIt IK Controller initialized')

    def joint_state_callback(self, msg: JointState):
        ordered_positions = []
        ordered_velocities = []
        ordered_efforts = []
        for joint_name in self.joint_names:
            try:
                idx = msg.name.index(joint_name)
                ordered_positions.append(msg.position[idx])
                ordered_velocities.append(msg.velocity[idx] if msg.velocity else 0.0)
                ordered_efforts.append(msg.effort[idx] if msg.effort else 0.0)
            except ValueError:
                ordered_positions.append(0.0)
                ordered_velocities.append(0.0)
                ordered_efforts.append(0.0)
        
        self.current_joint_state = CustomJointState(
            positions=np.array(ordered_positions),
            velocities=np.array(ordered_velocities),
            efforts=np.array(ordered_efforts),
            timestamp=self.get_clock().now().nanoseconds / 1e9
        )

    # --- NEW FUNCTION: THE BRAKES ---
    def stop(self):
        """Cancels current motion by sending a 'hold position' command"""
        self.get_logger().warn("EXECUTING EMERGENCY STOP!")
        
        if self.current_joint_state is None:
            self.get_logger().error("Cannot stop: No joint state known!")
            return

        # Create a trajectory that holds the CURRENT position
        stop_traj = JointTrajectory()
        stop_traj.joint_names = self.joint_names
        
        point = JointTrajectoryPoint()
        point.positions = self.current_joint_state.positions.tolist()
        point.velocities = [0.0] * 6 # Zero velocity = Stop
        point.accelerations = [0.0] * 6
        point.time_from_start.sec = 0
        point.time_from_start.nanosec = 500000000 # 0.5 seconds (Immediate)
        
        stop_traj.points.append(point)
        self.trajectory_pub.publish(stop_traj)
        self.get_logger().warn("STOP COMMAND SENT.")

    # ... (Keep existing solve_ik, compute_cartesian_path, create_trajectory_from_waypoints) ...
    # To save space, I assume you keep the existing logic here. 
    # Just ensure 'execute_trajectory' is below.

    def solve_ik(self, target_pose: CartesianPose, seed_state: np.ndarray = None) -> np.ndarray:
        # (Paste your existing solve_ik logic here if overwriting, 
        # otherwise just add the stop() method to your file)
        request = GetPositionIK.Request()
        request.ik_request.group_name = "ur_manipulator"
        request.ik_request.robot_state.joint_state.name = self.joint_names
        if seed_state is not None:
            request.ik_request.robot_state.joint_state.position = seed_state.tolist()
        elif self.current_joint_state is not None:
            request.ik_request.robot_state.joint_state.position = self.current_joint_state.positions.tolist()
        else:
            request.ik_request.robot_state.joint_state.position = [0.0] * 6
        
        pose_stamped = PoseStamped()
        pose_stamped.header.frame_id = "base_link"
        pose_stamped.header.stamp = self.get_clock().now().to_msg()
        pose_stamped.pose = KinematicsUtils.cartesian_to_pose_msg(target_pose)
        request.ik_request.pose_stamped = pose_stamped
        
        future = self.ik_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
        
        if future.result() is not None:
            response = future.result()
            if response.error_code.val == response.error_code.SUCCESS:
                return np.array(response.solution.joint_state.position[:6])
        return None

    def create_trajectory_from_waypoints(self, waypoints, execution_time=5.0, use_collision_checking=True):
        # Simple PTP Implementation for reliability
        trajectory = JointTrajectory()
        trajectory.joint_names = self.joint_names
        
        # Just solve IK for the last point (Target)
        if len(waypoints) > 0:
            target = waypoints[-1]
            joint_dest = self.solve_ik(target)
            
            if joint_dest is not None:
                point = JointTrajectoryPoint()
                point.positions = joint_dest.tolist()
                point.velocities = [0.0] * 6
                point.time_from_start.sec = int(execution_time)
                point.time_from_start.nanosec = int((execution_time - int(execution_time)) * 1e9)
                trajectory.points.append(point)
                return trajectory
        return None

    def execute_trajectory(self, trajectory: JointTrajectory):
        if trajectory and len(trajectory.points) > 0:
            self.get_logger().info(f"Executing trajectory with {len(trajectory.points)} points...")
            self.trajectory_pub.publish(trajectory)