#!/usr/bin/env python3
"""
Data structures for feeding robot project
"""

from dataclasses import dataclass
from typing import List
import numpy as np

@dataclass
class CartesianPose:
    """Represents end-effector pose in Cartesian space"""
    position: np.ndarray  # [x, y, z] in meters
    orientation: np.ndarray  # [roll, pitch, yaw] in radians
    
    def __post_init__(self):
        self.position = np.array(self.position)
        self.orientation = np.array(self.orientation)

@dataclass
class JointState:
    """Represents robot joint state"""
    positions: np.ndarray  # Joint angles (rad)
    velocities: np.ndarray  # Joint velocities (rad/s)
    efforts: np.ndarray  # Joint torques (Nm)
    timestamp: float  # Time in seconds
    
    def __post_init__(self):
        self.positions = np.array(self.positions)
        self.velocities = np.array(self.velocities)
        self.efforts = np.array(self.efforts)

@dataclass
class ForceData:
    """Represents force/torque at end-effector"""
    force: np.ndarray  # [fx, fy, fz] in Newtons
    torque: np.ndarray  # [tx, ty, tz] in Nm
    timestamp: float
    
    def __post_init__(self):
        self.force = np.array(self.force)
        self.torque = np.array(self.torque)
    
    def magnitude(self) -> float:
        """Calculate force magnitude"""
        return np.linalg.norm(self.force)

@dataclass
class TrajectoryPoint:
    """Single point in trajectory"""
    pose: CartesianPose
    joint_state: JointState
    force: ForceData
    phase: str  # 'approach', 'contact', 'retract', etc.

@dataclass
class PerformanceMetrics:
    """Performance analysis metrics"""
    position_rmse: float  # Root mean square error in position tracking
    force_max: float  # Maximum force encountered
    smoothness: float  # Jerk-based smoothness metric
    execution_time: float  # Total time taken
    safety_violations: int  # Number of safety limit violations
