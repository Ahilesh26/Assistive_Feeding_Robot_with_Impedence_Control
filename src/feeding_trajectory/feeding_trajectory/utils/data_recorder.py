#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import WrenchStamped
import pandas as pd
import os
import time
import datetime

class DataRecorder(Node):
    def __init__(self):
        super().__init__('data_recorder')
        
        # Setup Logs
        timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        self.log_dir = os.path.expanduser(f"~/feeding_robot_ws/logs/run_{timestamp}")
        os.makedirs(self.log_dir, exist_ok=True)
        
        self.joint_data = []
        self.force_data = []
        self.start_time = time.time()
        
        # Subscriptions
        self.create_subscription(JointState, '/joint_states', self.joint_cb, 10)
        # This topic comes from your motion script (we will add the publisher next)
        self.create_subscription(WrenchStamped, '/feeding/virtual_force', self.force_cb, 10)
        
        self.get_logger().info(f"Recording data to: {self.log_dir}")

    def joint_cb(self, msg):
        # Record Joint States
        t = time.time() - self.start_time
        # Assumes UR5e joint order: shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3
        # Note: Gazebo might publish in alphabetical order, but for plotting magnitude it's okay
        row = {'timestamp': t}
        for i, name in enumerate(msg.name):
            if i < 6:
                row[f'joint_{i+1}_pos'] = msg.position[i]
                row[f'joint_{i+1}_vel'] = msg.velocity[i]
                row[f'joint_{i+1}_effort'] = msg.effort[i]
        self.joint_data.append(row)

    def force_cb(self, msg):
        t = time.time() - self.start_time
        row = {
            'timestamp': t,
            'fx': msg.wrench.force.x,
            'fy': msg.wrench.force.y,
            'fz': msg.wrench.force.z,
            'magnitude': (msg.wrench.force.x**2 + msg.wrench.force.y**2 + msg.wrench.force.z**2)**0.5
        }
        self.force_data.append(row)

    def save_logs(self):
        if self.joint_data:
            pd.DataFrame(self.joint_data).to_csv(os.path.join(self.log_dir, 'joint_states.csv'), index=False)
        if self.force_data:
            pd.DataFrame(self.force_data).to_csv(os.path.join(self.log_dir, 'forces.csv'), index=False)
        self.get_logger().info("Logs saved successfully.")

def main(args=None):
    rclpy.init(args=args)
    node = DataRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.save_logs()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()