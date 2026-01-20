import rclpy
from rclpy.node import Node
from gazebo_msgs.msg import ModelStates

class GlobalTracker(Node):
    def __init__(self):
        super().__init__('global_tracker')
        self.subscription = self.create_subscription(
            ModelStates,
            '/model_states',
            self.listener_callback,
            10)
        print("📍 Global Tracker Active. Searching for all 'tb' robots...")

    def listener_callback(self, msg):
        found_any = False
        # Loop through all models currently in the Gazebo world
        for i, name in enumerate(msg.name):
            # This logic finds tb1, tb2, tb3... up to tb8 automatically
            if name.startswith('tb'): 
                pos = msg.pose[i].position
                print(f"🤖 {name} Position -> X: {pos.x:.2f}, Y: {pos.y:.2f}")
                found_any = True
        
        if found_any:
            print("-" * 30)

def main(args=None):
    rclpy.init(args=args)
    tracker = GlobalTracker()
    rclpy.spin(tracker)
    tracker.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
