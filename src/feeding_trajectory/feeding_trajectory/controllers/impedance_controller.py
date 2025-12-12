#!/usr/bin/env python3
"""
Impedance controller for safe human-robot interaction
"""

import numpy as np
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
import time

from ..utils.config_loader import ConfigLoader
from ..utils.data_types import CartesianPose, JointState as CustomJointState, ForceData

class ImpedanceController(Node):
    """
    Implements Cartesian impedance control for safe feeding
    
    The controller modulates stiffness and damping based on:
    1. Task phase (approach, contact, retract)
    2. Measured forces
    3. Proximity to human safety zones
    """
    
    def __init__(self):
        super().__init__('impedance_controller')
        
        # Load configuration
        self.config = ConfigLoader()
        self.impedance_params = self.config.get_impedance_params()
        self.safety_params = self.config.get_safety_params()
        
        # Current state
        self.current_joint_state = None
        self.current_phase = "approach"
        self.measured_force = np.zeros(3)
        self.measured_torque = np.zeros(3)
        
        # Impedance parameters (will be adapted)
        self.current_stiffness = np.array(
            self.impedance_params['stiffness']['translation']
        )
        self.current_damping = np.array(
            self.impedance_params['damping']['translation']
        )
        
        # Target and actual pose
        self.target_pose = None
        self.actual_pose = None
        
        # Subscribe to joint states
        self.joint_state_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10
        )
        
        # Publisher for impedance-modulated commands
        self.impedance_command_pub = self.create_publisher(
            Float64MultiArray,
            '/impedance_controller/command',
            10
        )
        
        # Control loop timer (100 Hz for smooth control)
        self.control_timer = self.create_timer(0.01, self.control_loop)
        
        self.get_logger().info('Impedance Controller initialized')
        self.get_logger().info(f'Base stiffness: {self.current_stiffness}')
        self.get_logger().info(f'Base damping: {self.current_damping}')
    
    def joint_state_callback(self, msg: JointState):
        """Update current joint state"""
        joint_names = self.config.get_joint_names()
        ordered_positions = []
        ordered_velocities = []
        ordered_efforts = []
        
        for joint_name in joint_names:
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
        
        # Estimate forces from joint efforts
        self.estimate_forces()
    
    def estimate_forces(self):
        """
        Estimate end-effector forces from joint torques
        Simplified approach: F ≈ J^T * τ
        In practice, you'd use the actual Jacobian
        """
        if self.current_joint_state is None:
            return
        
        # Simplified force estimation (scale joint efforts)
        # This is a placeholder - proper implementation would use Jacobian transpose
        efforts = self.current_joint_state.efforts
        self.measured_force = efforts[:3] * 0.1  # Scaling factor
        self.measured_torque = efforts[3:] * 0.1
    
    def set_target_pose(self, pose: CartesianPose, phase: str = "approach"):
        """
        Set target pose and task phase
        
        Args:
            pose: Desired end-effector pose
            phase: Task phase ('approach', 'contact', 'retract')
        """
        self.target_pose = pose
        self.current_phase = phase
        
        # Adapt impedance parameters based on phase
        self.adapt_impedance()
        
        self.get_logger().info(f'Target set: phase={phase}')
        self.get_logger().info(f'Adapted stiffness: {self.current_stiffness}')
    
    def adapt_impedance(self):
        """
        Adapt stiffness and damping based on task phase and safety
        """
        base_stiffness = np.array(
            self.impedance_params['stiffness']['translation']
        )
        base_damping = np.array(
            self.impedance_params['damping']['translation']
        )
        
        # Get adaptive gain for current phase
        adaptive_gains = self.impedance_params['adaptive_gains']
        gain = adaptive_gains.get(self.current_phase, 1.0)
        
        # Apply adaptive scaling
        self.current_stiffness = base_stiffness * gain
        self.current_damping = base_damping * gain
        
        # Additional safety adaptation based on measured force
        force_magnitude = np.linalg.norm(self.measured_force)
        force_limit = self.impedance_params['force_limits']['max_force']
        
        if force_magnitude > force_limit * 0.5:  # Approaching force limit
            # Reduce stiffness further for safety
            safety_factor = 1.0 - (force_magnitude / force_limit)
            safety_factor = max(0.1, safety_factor)  # Minimum 10% stiffness
            
            self.current_stiffness *= safety_factor
            self.get_logger().warn(
                f'Force detected: {force_magnitude:.2f}N, reducing stiffness'
            )
    
    def check_safety_limits(self) -> bool:
        """
        Check if current forces exceed safety limits
        
        Returns:
            True if safe, False if limits exceeded
        """
        force_magnitude = np.linalg.norm(self.measured_force)
        torque_magnitude = np.linalg.norm(self.measured_torque)
        
        max_force = self.impedance_params['force_limits']['max_force']
        max_torque = self.impedance_params['force_limits']['max_torque']
        
        if force_magnitude > max_force:
            self.get_logger().error(
                f'SAFETY VIOLATION: Force {force_magnitude:.2f}N exceeds limit {max_force}N'
            )
            return False
        
        if torque_magnitude > max_torque:
            self.get_logger().error(
                f'SAFETY VIOLATION: Torque {torque_magnitude:.2f}Nm exceeds limit {max_torque}Nm'
            )
            return False
        
        return True
    
    def compute_impedance_force(self, position_error: np.ndarray, 
                                velocity_error: np.ndarray) -> np.ndarray:
        """
        Compute desired force based on impedance law
        
        F = K * position_error + D * velocity_error
        
        Args:
            position_error: Difference between desired and actual position
            velocity_error: Difference between desired and actual velocity
        
        Returns:
            Desired force vector
        """
        force = (self.current_stiffness * position_error + 
                self.current_damping * velocity_error)
        
        # Limit force to safety bounds
        force_magnitude = np.linalg.norm(force)
        max_force = self.impedance_params['force_limits']['max_force']
        
        if force_magnitude > max_force:
            force = force * (max_force / force_magnitude)
            self.get_logger().warn('Force limited to safety bounds')
        
        return force
    
    def control_loop(self):
        """
        Main impedance control loop (runs at 100 Hz)
        """
        if self.target_pose is None or self.current_joint_state is None:
            return
        
        # Check safety
        if not self.check_safety_limits():
            self.get_logger().error('Safety limits exceeded - stopping control')
            # In real system, would trigger emergency stop
            return
        
        # For now, just publish current impedance parameters
        # In full implementation, this would compute and send corrective commands
        impedance_msg = Float64MultiArray()
        impedance_msg.data = [
            float(self.current_stiffness[0]),
            float(self.current_stiffness[1]),
            float(self.current_stiffness[2]),
            float(np.linalg.norm(self.measured_force))
        ]
        self.impedance_command_pub.publish(impedance_msg)
    
    def get_current_impedance(self):
        """Get current impedance parameters"""
        return {
            'stiffness': self.current_stiffness.copy(),
            'damping': self.current_damping.copy(),
            'phase': self.current_phase,
            'force': self.measured_force.copy()
        }

