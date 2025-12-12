import numpy as np
import yaml
import os
from ament_index_python.packages import get_package_share_directory

class ImpedanceCalculator:
    """
    Calculates virtual impedance forces based on tracking error.
    Equation: F = K * (x_desired - x_actual)
    """
    def __init__(self):
        # 1. Load the impedance_control section from robot_config.yaml
        pkg_path = get_package_share_directory('feeding_trajectory')
        config_path = os.path.join(pkg_path, 'config', 'robot_config.yaml')
        
        with open(config_path, 'r') as file:
            full_config = yaml.safe_load(file)
            self.config = full_config['impedance_control']
            self.safety = full_config['safety']

        # 2. Parse Matrices
        self.K_trans = np.diag(self.config['stiffness']['translation'])
        self.D_trans = np.diag(self.config['damping']['translation'])
        self.gains = self.config['adaptive_gains']
        
    def get_phase_stiffness(self, phase_name):
        """Returns the stiffness matrix scaled by the phase gain"""
        # Default to 1.0 if phase not found
        scale = self.gains.get(phase_name, 1.0)
        return self.K_trans * scale, scale

    def compute_virtual_force(self, current_pos, target_pos, phase_name):
        """
        Calculates the force the robot 'would' exert if it hit something.
        """
        stiffness, scale = self.get_phase_stiffness(phase_name)
        
        # Calculate error vector
        error = np.array(target_pos) - np.array(current_pos)
        
        # F = K * error
        force = stiffness @ error
        
        return force, scale

    def check_safety(self, force_vector):
        """Returns True if force is within safety limits"""
        magnitude = np.linalg.norm(force_vector)
        limit = self.config['force_limits']['max_force']
        
        if magnitude > limit:
            return False, magnitude
        return True, magnitude