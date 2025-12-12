#!/usr/bin/env python3
"""
Publishes monitoring data for real-time visualization
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, Float64, String
from geometry_msgs.msg import PoseStamped, WrenchStamped
from visualization_msgs.msg import Marker, MarkerArray
import numpy as np
from .data_types import JointState, CartesianPose, ForceData

class DataPublisher(Node):
    """Publishes data for real-time monitoring and visualization"""
    
    def __init__(self):
        super().__init__('data_publisher')
        
        # Publishers for PlotJuggler (easy to plot)
        self.joint_positions_pub = self.create_publisher(
            Float64MultiArray, '/feeding_robot/joint_positions', 10)
        
        self.joint_velocities_pub = self.create_publisher(
            Float64MultiArray, '/feeding_robot/joint_velocities', 10)
        
        self.joint_efforts_pub = self.create_publisher(
            Float64MultiArray, '/feeding_robot/joint_efforts', 10)
        
        self.ee_pose_pub = self.create_publisher(
            PoseStamped, '/feeding_robot/ee_pose', 10)
        
        self.force_pub = self.create_publisher(
            WrenchStamped, '/feeding_robot/force', 10)
        
        self.force_magnitude_pub = self.create_publisher(
            Float64, '/feeding_robot/force_magnitude', 10)
        
        self.tracking_error_pub = self.create_publisher(
            Float64, '/feeding_robot/tracking_error', 10)
        
        self.phase_pub = self.create_publisher(
            String, '/feeding_robot/phase', 10)
        
        # RViz visualization publishers
        self.trajectory_marker_pub = self.create_publisher(
            MarkerArray, '/feeding_robot/trajectory_markers', 10)
        
        self.force_vector_pub = self.create_publisher(
            Marker, '/feeding_robot/force_vector', 10)
        
        self.get_logger().info('Data Publisher initialized')
    
    def publish_joint_state(self, joint_state: JointState):
        """Publish joint state data"""
        # Positions
        msg = Float64MultiArray()
        msg.data = joint_state.positions.tolist()
        self.joint_positions_pub.publish(msg)
        
        # Velocities
        msg = Float64MultiArray()
        msg.data = joint_state.velocities.tolist()
        self.joint_velocities_pub.publish(msg)
        
        # Efforts (torques)
        msg = Float64MultiArray()
        msg.data = joint_state.efforts.tolist()
        self.joint_efforts_pub.publish(msg)
    
    def publish_ee_pose(self, pose: CartesianPose, frame_id: str = "base_link"):
        """Publish end-effector pose"""
        from ..utils.kinematics_utils import KinematicsUtils
        
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = frame_id
        msg.pose = KinematicsUtils.cartesian_to_pose_msg(pose)
        
        self.ee_pose_pub.publish(msg)
    
    def publish_force(self, force_data: ForceData, frame_id: str = "tool0"):
        """Publish force/torque data"""
        # Wrench message
        msg = WrenchStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = frame_id
        msg.wrench.force.x = float(force_data.force[0])
        msg.wrench.force.y = float(force_data.force[1])
        msg.wrench.force.z = float(force_data.force[2])
        msg.wrench.torque.x = float(force_data.torque[0])
        msg.wrench.torque.y = float(force_data.torque[1])
        msg.wrench.torque.z = float(force_data.torque[2])
        self.force_pub.publish(msg)
        
        # Force magnitude
        mag_msg = Float64()
        mag_msg.data = float(force_data.magnitude())
        self.force_magnitude_pub.publish(mag_msg)
    
    def publish_tracking_error(self, error: float):
        """Publish position tracking error"""
        msg = Float64()
        msg.data = float(error)
        self.tracking_error_pub.publish(msg)
    
    def publish_phase(self, phase: str):
        """Publish current task phase"""
        msg = String()
        msg.data = phase
        self.phase_pub.publish(msg)

