#!/usr/bin/env python3
"""Play the shared Fusion demo on /joint_states for visualization."""
import json
from pathlib import Path
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from ament_index_python.packages import get_package_share_directory
from motion_common import sample_motion

class MotionDemo(Node):
    def __init__(self):
        super().__init__('gamelanku_motion_demo')
        self.declare_parameter('speed',1.0);self.declare_parameter('loop',True)
        self.speed=float(self.get_parameter('speed').value)
        if not 0<self.speed<=1:raise ValueError('speed must be > 0 and <= 1')
        self.loop=bool(self.get_parameter('loop').value)
        path=Path(get_package_share_directory('gamelanku_description'))/'config/demo_motion.json'
        self.clip=json.loads(path.read_text(encoding='utf-8'))
        self.pub=self.create_publisher(JointState,'joint_states',10)
        self.start=self.get_clock().now();self.completed=False
        self.timer=self.create_timer(.02,self.tick)
        self.get_logger().info('Visual demo: eight joints, no hardware interface')
    def tick(self):
        now=self.get_clock().now();elapsed=max(0,(now-self.start).nanoseconds*1e-9-.8)*self.speed
        duration=self.clip['duration_s']
        if self.loop:elapsed%=duration+1.0
        position,velocity=sample_motion(self.clip,min(elapsed,duration))
        msg=JointState();msg.header.stamp=now.to_msg();msg.name=self.clip['joint_names']
        msg.position=position;msg.velocity=[v*self.speed for v in velocity]
        self.pub.publish(msg)
        if not self.loop and elapsed>=duration and not self.completed:
            self.completed=True;self.get_logger().info('Demo completed; holding neutral pose')

def main():
    rclpy.init();node=MotionDemo()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
