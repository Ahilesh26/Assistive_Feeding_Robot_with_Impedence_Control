#!/usr/bin/env python3
"""
Configuration loader for feeding robot
"""

import yaml
import os
from pathlib import Path
from typing import Dict, Any
import numpy as np
from .data_types import CartesianPose

class ConfigLoader:
    """Loads and manages robot configuration"""
    
    def __init__(self, config_file: str = None):
        if config_file is None:
            # Try to find config in installed share directory
            try:
                from ament_index_python.packages import get_package_share_directory
                package_share = get_package_share_directory('feeding_trajectory')
                config_file = os.path.join(package_share, 'config', 'robot_config.yaml')
                print(f"[DEBUG] Trying share directory: {config_file}")
                if not os.path.exists(config_file):
                    raise FileNotFoundError("Not in share directory")
            except Exception as e:
                # Fallback to local development path
                print(f"[DEBUG] Share directory failed: {e}")
                package_path = Path(__file__).parent.parent
                config_file = os.path.join(package_path, 'config', 'robot_config.yaml')
                print(f"[DEBUG] Trying local path: {config_file}")
        
        self.config_file = config_file
        print(f"[DEBUG] Final config path: {self.config_file}")
        print(f"[DEBUG] Config exists: {os.path.exists(self.config_file)}")
        self.config = self._load_config()
    
    def _load_config(self) -> Dict[str, Any]:
        """Load YAML configuration file"""
        try:
            with open(self.config_file, 'r') as f:
                config = yaml.safe_load(f)
            return config
        except FileNotFoundError:
            raise FileNotFoundError(f"Config file not found: {self.config_file}")
        except yaml.YAMLError as e:
            raise ValueError(f"Error parsing YAML config: {e}")
    
    def get_joint_names(self) -> list:
        """Get list of joint names"""
        return self.config['robot']['joint_names']
    
    def get_waypoints(self) -> Dict[str, CartesianPose]:
        """Get all feeding waypoints as CartesianPose objects"""
        waypoints = {}
        for name, data in self.config['feeding_waypoints'].items():
            waypoints[name] = CartesianPose(
                position=np.array(data['position']),
                orientation=np.array(data['orientation'])
            )
        return waypoints
    
    def get_impedance_params(self) -> Dict[str, Any]:
        """Get impedance control parameters"""
        return self.config['impedance_control']
    
    def get_safety_params(self) -> Dict[str, Any]:
        """Get safety parameters"""
        return self.config['safety']
    
    def get_trajectory_params(self) -> Dict[str, Any]:
        """Get trajectory parameters"""
        return self.config['trajectory']
    
    def get_visualization_params(self) -> Dict[str, Any]:
        """Get visualization parameters"""
        return self.config['visualization']
    
    def get_stiffness_for_phase(self, phase: str) -> np.ndarray:
        """Get adaptive stiffness based on task phase"""
        base_stiffness = np.array(self.config['impedance_control']['stiffness']['translation'])
        adaptive_factor = self.config['impedance_control']['adaptive_gains'].get(phase, 1.0)
        return base_stiffness * adaptive_factor
    
    def get_damping_for_phase(self, phase: str) -> np.ndarray:
        """Get adaptive damping based on task phase"""
        base_damping = np.array(self.config['impedance_control']['damping']['translation'])
        adaptive_factor = self.config['impedance_control']['adaptive_gains'].get(phase, 1.0)
        return base_damping * adaptive_factor
    
    def is_pose_safe(self, position: np.ndarray) -> bool:
        """Check if pose is within safe workspace limits"""
        limits = self.config['safety']['workspace_limits']
        
        if not (limits['x_min'] <= position[0] <= limits['x_max']):
            return False
        if not (limits['y_min'] <= position[1] <= limits['y_max']):
            return False
        if not (limits['z_min'] <= position[2] <= limits['z_max']):
            return False
        
        return True
    
    def is_in_human_zone(self, position: np.ndarray) -> bool:
        """Check if position is within human safety zone"""
        human_zone = self.config['safety']['human_zone']
        center = np.array(human_zone['center'])
        radius = human_zone['radius']
        
        distance = np.linalg.norm(position - center)
        return distance <= radius
    
    def is_in_workspace(self, position: np.ndarray) -> bool:
        """
        Alias for is_pose_safe - check if position is within workspace limits
        
        Args:
            position: numpy array [x, y, z]
        
        Returns:
            bool: True if within workspace
        """
        return self.is_pose_safe(position)
    
    def get_force_limit(self) -> float:
        """Get maximum allowed force from safety config"""
        return self.config.get('safety', {}).get('max_force', 10.0)