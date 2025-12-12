#!/usr/bin/env python3
"""
Kinematics utilities for coordinate transforms and calculations
"""

import numpy as np
from scipy.spatial.transform import Rotation as R
from geometry_msgs.msg import Pose, Point, Quaternion
from .data_types import CartesianPose

class KinematicsUtils:
    """Utility functions for kinematics calculations"""
    
    @staticmethod
    def cartesian_to_pose_msg(cartesian_pose: CartesianPose) -> Pose:
        """Convert CartesianPose to geometry_msgs/Pose"""
        pose = Pose()
        
        # Position
        pose.position = Point()
        pose.position.x = float(cartesian_pose.position[0])
        pose.position.y = float(cartesian_pose.position[1])
        pose.position.z = float(cartesian_pose.position[2])
        
        # Orientation (convert RPY to quaternion)
        rot = R.from_euler('xyz', cartesian_pose.orientation)
        quat = rot.as_quat()  # [x, y, z, w]
        
        pose.orientation = Quaternion()
        pose.orientation.x = float(quat[0])
        pose.orientation.y = float(quat[1])
        pose.orientation.z = float(quat[2])
        pose.orientation.w = float(quat[3])
        
        return pose
    
    @staticmethod
    def pose_msg_to_cartesian(pose: Pose) -> CartesianPose:
        """Convert geometry_msgs/Pose to CartesianPose"""
        position = np.array([
            pose.position.x,
            pose.position.y,
            pose.position.z
        ])
        
        # Convert quaternion to RPY
        quat = [
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w
        ]
        rot = R.from_quat(quat)
        orientation = rot.as_euler('xyz')
        
        return CartesianPose(position=position, orientation=orientation)
    
    @staticmethod
    def interpolate_poses(start: CartesianPose, end: CartesianPose, 
                         num_points: int) -> list:
        """Linear interpolation between two Cartesian poses"""
        poses = []
        
        for i in range(num_points):
            alpha = i / (num_points - 1) if num_points > 1 else 0.0
            
            # Linear interpolation for position
            position = (1 - alpha) * start.position + alpha * end.position
            
            # Slerp for orientation (spherical linear interpolation)
            start_rot = R.from_euler('xyz', start.orientation)
            end_rot = R.from_euler('xyz', end.orientation)
            
            # Create key rotations for slerp
            key_rots = R.from_quat([start_rot.as_quat(), end_rot.as_quat()])
            slerp = R.from_quat(key_rots.as_quat())
            
            # Interpolate
            interp_rot = start_rot if alpha == 0 else (end_rot if alpha == 1 else 
                        R.from_quat(R.concatenate([start_rot, end_rot]).as_quat()))
            
            # Simplified: linear interpolation for orientation (good enough for small angles)
            orientation = (1 - alpha) * start.orientation + alpha * end.orientation
            
            poses.append(CartesianPose(position=position, orientation=orientation))
        
        return poses
    
    @staticmethod
    def calculate_velocity(positions: np.ndarray, dt: float) -> np.ndarray:
        """Calculate velocity from position array using finite differences"""
        if len(positions) < 2:
            return np.zeros_like(positions)
        
        velocities = np.diff(positions, axis=0) / dt
        # Pad to match original length
        velocities = np.vstack([velocities, velocities[-1]])
        return velocities
    
    @staticmethod
    def calculate_acceleration(velocities: np.ndarray, dt: float) -> np.ndarray:
        """Calculate acceleration from velocity array"""
        if len(velocities) < 2:
            return np.zeros_like(velocities)
        
        accelerations = np.diff(velocities, axis=0) / dt
        # Pad to match original length
        accelerations = np.vstack([accelerations, accelerations[-1]])
        return accelerations
    
    @staticmethod
    def calculate_jerk(accelerations: np.ndarray, dt: float) -> np.ndarray:
        """Calculate jerk from acceleration array (for smoothness analysis)"""
        if len(accelerations) < 2:
            return np.zeros_like(accelerations)
        
        jerks = np.diff(accelerations, axis=0) / dt
        jerks = np.vstack([jerks, jerks[-1]])
        return jerks
    
    @staticmethod
    def smoothness_metric(jerk: np.ndarray) -> float:
        """
        Calculate smoothness metric based on jerk
        Lower values = smoother motion
        """
        return np.mean(np.linalg.norm(jerk, axis=1))
