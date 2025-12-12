#!/usr/bin/env python3
"""
Data logger for feeding robot - saves all metrics to files
"""

import os
import csv
import json
from datetime import datetime
from pathlib import Path
from typing import List, Dict
import numpy as np
from .data_types import JointState, ForceData, TrajectoryPoint, PerformanceMetrics

class DataLogger:
    """Logs robot data to CSV and JSON files"""
    
    def __init__(self, log_dir: str = None):
        """
        Initialize data logger
        
        Args:
            log_dir: Directory to save logs (default: ~/feeding_robot_ws/logs)
        """
        if log_dir is None:
            log_dir = os.path.expanduser("~/feeding_robot_ws/logs")
        
        # Create timestamped subdirectory
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.log_dir = os.path.join(log_dir, f"run_{timestamp}")
        Path(self.log_dir).mkdir(parents=True, exist_ok=True)
        
        print(f"[DataLogger] Logging to: {self.log_dir}")
        
        # Initialize CSV files
        self._init_csv_files()
        
        # Storage for trajectory data
        self.trajectory_points: List[TrajectoryPoint] = []
        
    def _init_csv_files(self):
        """Initialize CSV files with headers"""
        
        # Joint states CSV
        self.joint_states_file = os.path.join(self.log_dir, "joint_states.csv")
        with open(self.joint_states_file, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow([
                'timestamp', 
                'joint_1_pos', 'joint_2_pos', 'joint_3_pos',
                'joint_4_pos', 'joint_5_pos', 'joint_6_pos',
                'joint_1_vel', 'joint_2_vel', 'joint_3_vel',
                'joint_4_vel', 'joint_5_vel', 'joint_6_vel',
                'joint_1_effort', 'joint_2_effort', 'joint_3_effort',
                'joint_4_effort', 'joint_5_effort', 'joint_6_effort'
            ])
        
        # End-effector pose CSV
        self.ee_pose_file = os.path.join(self.log_dir, "end_effector_pose.csv")
        with open(self.ee_pose_file, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow([
                'timestamp', 'x', 'y', 'z', 'roll', 'pitch', 'yaw'
            ])
        
        # Forces CSV
        self.forces_file = os.path.join(self.log_dir, "forces.csv")
        with open(self.forces_file, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow([
                'timestamp', 'fx', 'fy', 'fz', 'tx', 'ty', 'tz', 'magnitude'
            ])
        
        # Tracking errors CSV
        self.errors_file = os.path.join(self.log_dir, "tracking_errors.csv")
        with open(self.errors_file, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow([
                'timestamp', 'position_error', 'orientation_error', 'phase'
            ])
    
    def log_joint_state(self, joint_state: JointState):
        """Log joint state data"""
        with open(self.joint_states_file, 'a', newline='') as f:
            writer = csv.writer(f)
            row = [joint_state.timestamp]
            row.extend(joint_state.positions.tolist())
            row.extend(joint_state.velocities.tolist())
            row.extend(joint_state.efforts.tolist())
            writer.writerow(row)
    
    def log_ee_pose(self, timestamp: float, position: np.ndarray, orientation: np.ndarray):
        """Log end-effector pose"""
        with open(self.ee_pose_file, 'a', newline='') as f:
            writer = csv.writer(f)
            row = [timestamp]
            row.extend(position.tolist())
            row.extend(orientation.tolist())
            writer.writerow(row)
    
    def log_force(self, force_data: ForceData):
        """Log force data"""
        with open(self.forces_file, 'a', newline='') as f:
            writer = csv.writer(f)
            row = [force_data.timestamp]
            row.extend(force_data.force.tolist())  # fx, fy, fz
            row.extend(force_data.torque.tolist())  # tx, ty, tz
            row.append(force_data.magnitude())  # Calculate magnitude
            writer.writerow(row)
    
    def log_tracking_error(self, timestamp: float, position_error: float, 
                          orientation_error: float, phase: str):
        """Log tracking errors"""
        with open(self.errors_file, 'a', newline='') as f:
            writer = csv.writer(f)
            writer.writerow([timestamp, position_error, orientation_error, phase])
    
    def add_trajectory_point(self, point: TrajectoryPoint):
        """Add trajectory point to memory"""
        self.trajectory_points.append(point)
    
    def save_summary(self, metrics: PerformanceMetrics):
        """Save performance summary as JSON"""
        summary_file = os.path.join(self.log_dir, "performance_summary.json")
        
        summary = {
            'timestamp': datetime.now().isoformat(),
            'metrics': {
                'position_rmse': float(metrics.position_rmse),
                'max_force': float(metrics.force_max),
                'smoothness': float(metrics.smoothness),
                'execution_time': float(metrics.execution_time),
                'safety_violations': int(metrics.safety_violations)
            },
            'num_trajectory_points': len(self.trajectory_points)
        }
        
        with open(summary_file, 'w') as f:
            json.dump(summary, f, indent=2)
        
        print(f"[DataLogger] Performance summary saved to: {summary_file}")
    
    def get_log_directory(self) -> str:
        """Get the log directory path"""
        return self.log_dir

