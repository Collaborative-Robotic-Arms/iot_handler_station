import os
import yaml
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from std_msgs.msg import Bool
from trajectory_msgs.msg import JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory
from builtin_interfaces.msg import Duration
from watchdog.observers import Observer
from watchdog.events import FileSystemEventHandler

class AssemblyQueueManager(Node, FileSystemEventHandler):
    def __init__(self):
        super().__init__('assembly_queue_manager')
        
        # 1. Setup Action Client for the ABB IRB120
        self._action_client = ActionClient(self, FollowJointTrajectory, '/irb120_trajectory_controller/follow_joint_trajectory')
        
        # 2. Wait for Start Flag
        self.create_subscription(Bool, '/start_assembly', self.start_callback, 10)
        
        self.plan_ready = False
        self.full_trajectory_points = []
        self.joint_names = []
        self.watch_path = os.path.expanduser("~/trajectory_plans")

    def on_closed(self, event):
        if event.src_path.endswith("assembly_plan.yaml"):
            self.get_logger().info(f"New plan detected: {event.src_path}")
            self.parse_yaml(event.src_path)

    def parse_yaml(self, file_path):
        try:
            with open(file_path, 'r') as f:
                data = yaml.safe_load(f)
            
            self.joint_names = data['joint_names']
            raw_points = data['points']
            processed_points = []
            
            previous_time = 0.0
            for pt in raw_points:
                # Subtract previous time to get the duration of THIS specific segment
                current_global_time = float(pt['time_from_start'])
                segment_duration = current_global_time - previous_time
                
                point = JointTrajectoryPoint()
                point.positions = [float(p) for p in pt['positions']]
                # Convert float seconds to ROS 2 Duration
                point.time_from_start = Duration(
                    sec=int(segment_duration), 
                    nanosec=int((segment_duration % 1) * 1e9)
                )
                
                processed_points.append(point)
                previous_time = current_global_time
            
            self.full_trajectory_points = processed_points
            self.plan_ready = True
            self.get_logger().info(f"Parsed {len(processed_points)} points. Waiting for start flag...")
        except Exception as e:
            self.get_logger().error(f"Failed to parse YAML: {e}")

    def start_callback(self, msg):
        if msg.data and self.plan_ready:
            self.get_logger().info("Start flag received! Executing assembly...")
            self.send_goal()
        elif not self.plan_ready:
            self.get_logger().warn("Start flag received but no valid plan in folder!")

    def send_goal(self):
        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory.joint_names = self.joint_names
        
        # Re-calculating time_from_start for the final message 
        # to ensure the controller sees a cumulative timeline
        cumulative_time = 0.0
        for i, pt in enumerate(self.full_trajectory_points):
            segment_time = pt.time_from_start.sec + (pt.time_from_start.nanosec / 1e9)
            cumulative_time += segment_time
            
            pt.time_from_start = Duration(
                sec=int(cumulative_time),
                nanosec=int((cumulative_time % 1) * 1e9)
            )
            goal_msg.trajectory.points.append(pt)

        self._action_client.wait_for_server()
        self._action_client.send_goal_async(goal_msg)
        self.plan_ready = False # Reset for next file

def main():
    rclpy.init()
    node = AssemblyQueueManager()
    
    # Start Watchdog Observer
    observer = Observer()
    observer.schedule(node, node.watch_path, recursive=False)
    observer.start()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    
    observer.stop()
    observer.join()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()