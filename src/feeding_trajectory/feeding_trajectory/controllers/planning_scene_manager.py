#!/usr/bin/env python3
"""
Planning Scene Manager - Person at x=0.72
"""

import rclpy
from rclpy.node import Node
from moveit_msgs.msg import PlanningScene, CollisionObject
from geometry_msgs.msg import Pose
from shape_msgs.msg import SolidPrimitive
import time

class PlanningSceneManager(Node):
    """Manages MoveIt planning scene"""
    
    def __init__(self):
        super().__init__('planning_scene_manager')
        
        self.scene_pub = self.create_publisher(
            PlanningScene,
            '/planning_scene',
            10
        )
        
        self.get_logger().info('Planning Scene Manager initialized')
        time.sleep(1.0)
    
    def add_collision_object(self, name: str, pose: Pose, 
                            size: list, shape_type: int = SolidPrimitive.BOX):
        """Add collision object"""
        collision_object = CollisionObject()
        collision_object.header.frame_id = "base_link"
        collision_object.header.stamp = self.get_clock().now().to_msg()
        collision_object.id = name
        
        primitive = SolidPrimitive()
        primitive.type = shape_type
        
        if shape_type == SolidPrimitive.BOX:
            primitive.dimensions = size
        elif shape_type == SolidPrimitive.CYLINDER:
            primitive.dimensions = size
        elif shape_type == SolidPrimitive.SPHERE:
            primitive.dimensions = [size[0]]
        
        collision_object.primitives = [primitive]
        collision_object.primitive_poses = [pose]
        collision_object.operation = CollisionObject.ADD
        
        planning_scene = PlanningScene()
        planning_scene.world.collision_objects = [collision_object]
        planning_scene.is_diff = True
        
        self.scene_pub.publish(planning_scene)
        self.get_logger().info(f'Added collision object: {name}')
    
    def setup_feeding_environment(self):
        """Setup with person at x=0.72"""
        self.get_logger().info('Setting up environment: person at x=0.72...')
        
        # PERSON TORSO
        person_torso_pose = Pose()
        person_torso_pose.position.x = 0.72
        person_torso_pose.position.y = 0.0
        person_torso_pose.position.z = 0.55
        person_torso_pose.orientation.w = 1.0
        
        self.add_collision_object(
            name="person_torso",
            pose=person_torso_pose,
            size=[0.16, 0.30, 0.38],
            shape_type=SolidPrimitive.BOX
        )
        time.sleep(0.2)
        
        # PERSON HEAD
        person_head_pose = Pose()
        person_head_pose.position.x = 0.72
        person_head_pose.position.y = 0.0
        person_head_pose.position.z = 0.83
        person_head_pose.orientation.w = 1.0
        
        self.add_collision_object(
            name="person_head",
            pose=person_head_pose,
            size=[0.15],
            shape_type=SolidPrimitive.SPHERE
        )
        time.sleep(0.2)
        
        # LEFT ARM
        left_arm_pose = Pose()
        left_arm_pose.position.x = 0.72
        left_arm_pose.position.y = 0.20
        left_arm_pose.position.z = 0.50
        left_arm_pose.orientation.w = 1.0
        
        self.add_collision_object(
            name="person_left_arm",
            pose=left_arm_pose,
            size=[0.32, 0.035],
            shape_type=SolidPrimitive.CYLINDER
        )
        time.sleep(0.2)
        
        # RIGHT ARM
        right_arm_pose = Pose()
        right_arm_pose.position.x = 0.72
        right_arm_pose.position.y = -0.20
        right_arm_pose.position.z = 0.50
        right_arm_pose.orientation.w = 1.0
        
        self.add_collision_object(
            name="person_right_arm",
            pose=right_arm_pose,
            size=[0.32, 0.035],
            shape_type=SolidPrimitive.CYLINDER
        )
        time.sleep(0.2)
        
        # TABLE
        table_top_pose = Pose()
        table_top_pose.position.x = 0.35
        table_top_pose.position.y = 0.60
        table_top_pose.position.z = 0.41
        table_top_pose.orientation.w = 1.0
        
        self.add_collision_object(
            name="side_table",
            pose=table_top_pose,
            size=[0.30, 0.25, 0.02],
            shape_type=SolidPrimitive.BOX
        )
        time.sleep(0.2)
        
        # CHAIR SEAT
        chair_seat_pose = Pose()
        chair_seat_pose.position.x = 0.77
        chair_seat_pose.position.y = 0.0
        chair_seat_pose.position.z = 0.275
        chair_seat_pose.orientation.w = 1.0
        
        self.add_collision_object(
            name="chair_seat",
            pose=chair_seat_pose,
            size=[0.38, 0.38, 0.05],
            shape_type=SolidPrimitive.BOX
        )
        time.sleep(0.2)
        
        # CHAIR BACKREST
        chair_back_pose = Pose()
        chair_back_pose.position.x = 0.94
        chair_back_pose.position.y = 0.0
        chair_back_pose.position.z = 0.48
        chair_back_pose.orientation.w = 1.0
        
        self.add_collision_object(
            name="chair_backrest",
            pose=chair_back_pose,
            size=[0.05, 0.38, 0.45],
            shape_type=SolidPrimitive.BOX
        )
        time.sleep(0.2)
        
        # PLATE
        plate_pose = Pose()
        plate_pose.position.x = 0.35
        plate_pose.position.y = 0.58
        plate_pose.position.z = 0.43
        plate_pose.orientation.w = 1.0
        
        self.add_collision_object(
            name="plate",
            pose=plate_pose,
            size=[0.02, 0.09],
            shape_type=SolidPrimitive.CYLINDER
        )
        
        self.get_logger().info('✓ Environment complete!')
        self.get_logger().info('  - Person at x=0.72')
        self.get_logger().info('  - Table at (0.35, 0.60)')
    
    def clear_scene(self):
        """Remove all collision objects"""
        planning_scene = PlanningScene()
        planning_scene.is_diff = True
        planning_scene.world.collision_objects = []
        self.scene_pub.publish(planning_scene)
        self.get_logger().info('Planning scene cleared')


def main(args=None):
    rclpy.init(args=args)
    manager = PlanningSceneManager()
    manager.setup_feeding_environment()
    manager.get_logger().info('Ready. Press Ctrl+C to exit.')
    
    try:
        rclpy.spin(manager)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()