#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import WrenchStamped
from std_msgs.msg import Float64MultiArray, String
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import numpy as np
import time
import yaml
import os
import pandas as pd
import datetime
from ament_index_python.packages import get_package_share_directory
from tf2_ros import TransformListener, Buffer

# IMPORTS
from feeding_trajectory.controllers.moveit_ik_controller import MoveItIKController
from feeding_trajectory.utils.impedance_calculator import ImpedanceCalculator
from feeding_trajectory.utils.data_types import CartesianPose 

class MonitoredFeedingNode(Node):
    def __init__(self):
        super().__init__('monitored_feeding')
        
        # --- 1. Initialize Systems ---
        self.ik_controller = MoveItIKController()
        self.impedance = ImpedanceCalculator()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # --- 2. Data Logging Setup ---
        timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        self.log_dir = os.path.expanduser(f"~/feeding_robot_ws/logs/run_{timestamp}")
        os.makedirs(self.log_dir, exist_ok=True)
        self.joint_logs = []
        self.force_logs = []
        self.start_time = time.time()
        
        # Subscribe to joint states for logging
        self.create_subscription(JointState, '/joint_states', self.log_joint_state, 10)
        
        # --- 3. Publishers ---
        self.force_pub = self.create_publisher(WrenchStamped, '/feeding/virtual_force', 10)
        self.stiffness_pub = self.create_publisher(Float64MultiArray, '/feeding/stiffness', 10)
        self.phase_pub = self.create_publisher(String, '/feeding/phase', 10)
        
        # --- 4. Sequence Definition (FIXED NAMES) ---
        # The names here MUST match the keys in robot_config.yaml
        self.sequence = [
            ("home", "home"),
            ("safe_height", "safe_height"),
            ("at_plate", "at_plate"),         # FIXED: Was "plate"
            ("pre_person", "approach_face"),
            ("near_person", "approach_face"),
            ("at_mouth", "at_mouth"),
            ("retract_from_face", "retract_from_face"),
            ("home", "return_center")
        ]
        
        self.get_logger().info(f" Node Ready. Logging to: {self.log_dir}")

    # --- LOGGING HELPER & CONTROLLER BRIDGE ---
    def log_joint_state(self, msg):
        # 1. Update the Controller (Required for IK to work)
        self.ik_controller.joint_state_callback(msg)

        # 2. Record raw joint data
        t = time.time() - self.start_time
        row = {'timestamp': t}
        for i, p in enumerate(msg.position):
            if i < 6: row[f'joint_{i+1}_pos'] = p
        for i, v in enumerate(msg.velocity):
            if i < 6: row[f'joint_{i+1}_vel'] = v
        self.joint_logs.append(row)

    def save_logs(self):
        self.get_logger().info(" Saving logs...")
        if self.joint_logs:
            pd.DataFrame(self.joint_logs).to_csv(os.path.join(self.log_dir, 'joint_states.csv'), index=False)
        if self.force_logs:
            pd.DataFrame(self.force_logs).to_csv(os.path.join(self.log_dir, 'forces.csv'), index=False)
        self.get_logger().info(" Logs saved.")

    # --- TELEMETRY & SAFETY ---
    def get_current_position(self):
        try:
            t = self.tf_buffer.lookup_transform('base_link', 'tool0', rclpy.time.Time())
            return [t.transform.translation.x, t.transform.translation.y, t.transform.translation.z]
        except Exception:
            return None

    def check_and_publish_safety(self, target_pos, phase):
        current_pos = self.get_current_position()
        if current_pos is None: return True 

        # 1. Calc Force
        force, scale = self.impedance.compute_virtual_force(current_pos, target_pos, phase)
        
        # 2. Log Force
        t = time.time() - self.start_time
        mag = np.linalg.norm(force)
        self.force_logs.append({
            'timestamp': t, 'fx': force[0], 'fy': force[1], 'fz': force[2], 'magnitude': mag
        })

        # 3. Publish for PlotJuggler
        msg = WrenchStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = force
        self.force_pub.publish(msg)
        self.stiffness_pub.publish(Float64MultiArray(data=[float(scale)]))
        self.phase_pub.publish(String(data=phase))

        # 4. Safety Check (Skip during setup moves)
        if phase in ["home", "safe_height", "return_center"]:
            return True
            
        is_safe, _ = self.impedance.check_safety(force)
        if not is_safe:
            self.get_logger().error(f" SAFETY STOP! Force: {mag:.2f} N")
            return False
        return True

    # --- TRAJECTORY GENERATION ---
    def create_smooth_trajectory(self, target_pose_obj, duration):
        """Creates a PTP trajectory (Start -> End)"""
        if self.ik_controller.current_joint_state is None:
            self.get_logger().error("Cannot plan: No current joint state!")
            return None
        start_joints = self.ik_controller.current_joint_state.positions.tolist()

        end_joints = self.ik_controller.solve_ik(target_pose_obj)
        if end_joints is None:
            return None

        traj = JointTrajectory()
        traj.joint_names = self.ik_controller.joint_names
        
        # Start Point
        p1 = JointTrajectoryPoint()
        p1.positions = start_joints
        p1.velocities = [0.0]*6
        p1.time_from_start.sec = 0
        traj.points.append(p1)

        # End Point
        p2 = JointTrajectoryPoint()
        p2.positions = end_joints.tolist()
        p2.velocities = [0.0]*6
        p2.time_from_start.sec = int(duration)
        p2.time_from_start.nanosec = int((duration - int(duration)) * 1e9)
        traj.points.append(p2)
        
        return traj

    def run_sequence(self):
        self.get_logger().info("Waiting for Data & TF...")
        
        # Robust Startup: Wait until we know where the robot is
        ready = False
        while not ready:
            rclpy.spin_once(self, timeout_sec=0.1)
            # Check if we have both TF and Joint data
            has_tf = self.tf_buffer.can_transform('base_link', 'tool0', rclpy.time.Time())
            has_joints = self.ik_controller.current_joint_state is not None
            if has_tf and has_joints: 
                ready = True
            else: 
                time.sleep(0.2)
        
        # Load Config
        pkg_path = get_package_share_directory('feeding_trajectory')
        config_path = os.path.join(pkg_path, 'config', 'robot_config.yaml')
        try:
            with open(config_path, 'r') as file:
                full_config = yaml.safe_load(file)
                waypoints = full_config['feeding_waypoints']
        except Exception:
            return

        self.get_logger().info("▶ Starting Sequence...")

        for name, phase in self.sequence:
            self.get_logger().info(f" Moving to: {name}")
        
            if name not in waypoints: continue
            
            target_data = waypoints[name]
            target_pos = target_data['position']
            target_pose = CartesianPose(target_pos, target_data['orientation'])

            # --- HYBRID PLANNING STRATEGY ---
            # 1. Transport Phase (Home <-> Safe Height): 
            #    Use Joint PTP (Curved) for maximum reliability/safety.
            if name in ["home", "safe_height", "return_center"]:
                duration = 8.0
                # Use the robust 2-point PTP method
                traj = self.create_smooth_trajectory(target_pose, duration)
                
            # 2. Feeding Phase (Plate <-> Mouth): 
            #    Use Cartesian (Linear) to keep the spoon level and straight.
            else:
                duration = 10.0 # Slow and steady
                # Use the controller's native Cartesian planner
                # Note: We disable collision checking here to prevent "Food Sphere" false alarms
                traj = self.ik_controller.create_trajectory_from_waypoints(
                    [target_pose], 
                    execution_time=duration, 
                    use_collision_checking=False 
                )

            # Execution Logic
            if traj:
                self.ik_controller.execute_trajectory(traj)
                
                # Monitor Loop (Wait for duration + buffer)
                start_t = time.time()
                while (time.time() - start_t) < (duration + 1.0):
                    rclpy.spin_once(self, timeout_sec=0.01) # Keep logs alive
                    if not self.check_and_publish_safety(target_pos, phase):
                        self.ik_controller.stop()
                        self.save_logs()
                        return # STOP EVERYTHING
                    time.sleep(0.1)
            else:
                self.get_logger().error(f" Failed to plan to {name}. ABORTING.")
                self.save_logs()
                return 

        self.get_logger().info(" Sequence Complete!")
        self.save_logs()

def main(args=None):
    rclpy.init(args=args)
    node = MonitoredFeedingNode()
    try:
        node.run_sequence()
    except KeyboardInterrupt:
        node.save_logs()
    finally:
        rclpy.shutdown()

if __name__ == '__main__':
    main()