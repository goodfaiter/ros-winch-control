import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Joy
from std_msgs.msg import Float64MultiArray

class MinimalSubscriber(Node):

    def __init__(self):
        super().__init__('minimal_subscriber')
        self.subscription = self.create_subscription(Joy, 'joy', self.listener_callback, 10)
        self.subscription  # prevent unused variable warning
        self.publisher = self.create_publisher(Float64MultiArray, '/joint_group_velocity_controller/commands', 10)

    def listener_callback(self, msg_in):
        
        cmd_1 = 0.0
        if msg_in.buttons[13]:
            cmd_1 = 1.0
        elif msg_in.buttons[14]:
            cmd_1 = -1.0
            
        cmd_2 = 0.0
        if msg_in.buttons[11]:
            cmd_2 = 1.0
        elif msg_in.buttons[12]:
            cmd_2 = -1.0 
        
        msg_out = Float64MultiArray()
        msg_out.data = [cmd_1, cmd_2]
        self.publisher.publish(msg_out)


def main(args=None):
    rclpy.init(args=args)

    minimal_subscriber = MinimalSubscriber()

    rclpy.spin(minimal_subscriber)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    minimal_subscriber.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()