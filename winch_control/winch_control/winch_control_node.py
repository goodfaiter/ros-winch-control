import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Joy
from std_msgs.msg import Float64MultiArray

from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus

from winch_control_interfaces.action import ControlTendonLength

class MinimalSubscriber(Node):

    def __init__(self):
        super().__init__('minimal_subscriber')
        self.subscription = self.create_subscription(Joy, 'joy', self.listener_callback, 10)
        self.subscription  # prevent unused variable warning
        self.publisher = self.create_publisher(Float64MultiArray, '/set_tendon_length/manual', 10)

        self._action_client = ActionClient(self, ControlTendonLength, '/set_tendon_length')
        self.get_logger().info('Waiting for action server...')
        self._action_client.wait_for_server()




    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Goal rejected :(')
            return

        self.get_logger().info('Goal accepted :)')

        self._get_result_future = goal_handle.get_result_async()
        # self._get_result_future.add_done_callback(self.get_result_callback)

    def feedback_callback(self, feedback):
        self.get_logger().info('Received feedback: {0}'.format(feedback.feedback.tendon1_error))

    # def get_result_callback(self, future):
    #     result = future.result().result
    #     status = future.result().status
    #     if status == GoalStatus.STATUS_SUCCEEDED:
    #         self.get_logger().info('Goal succeeded! Result: {0}'.format(result.tendon1_target_length))
    #     else:
    #         self.get_logger().info('Goal failed with status: {0}'.format(status))

    #     # Shutdown after receiving a result
    #     rclpy.shutdown()

    def send_goal(self, tendon1_length, tendon2_length):

        goal_msg = ControlTendonLength.Goal()
        goal_msg.tendon1_desired_length = tendon1_length
        goal_msg.tendon2_desired_length = tendon2_length
        goal_msg.tolerance = 0.1

        self.get_logger().info('Sending goal request...')

        self._send_goal_future = self._action_client.send_goal_async(goal_msg, feedback_callback=self.feedback_callback)

        self._send_goal_future.add_done_callback(self.goal_response_callback)



    def listener_callback(self, msg_in):
        L1=5
        X=0
        Δ=2

        if msg_in.buttons[L1]: 
            if msg_in.buttons[X]: 
                self.send_goal(0.1, 0.3)
            elif msg_in.buttons[Δ]: 
                self.send_goal(0.3, 0.1)

        else:
            cmd_1_close = -1.0
            cmd_2_close = -1.0
            cmd_1_open = 1.0
            cmd_2_open = 1.0

            if msg_in.buttons[0]:
                cmd_1 = cmd_1_close
                cmd_2 = cmd_2_close
            elif msg_in.buttons[1]:
                cmd_1 = cmd_1_open
                cmd_2 = cmd_2_close            
            elif msg_in.buttons[3]:
                cmd_1 = cmd_1_close
                cmd_2 = cmd_2_open    
            elif msg_in.buttons[2]:
                cmd_1 = cmd_1_open
                cmd_2 = cmd_2_open  
            else: 
                cmd_1 = msg_in.axes[6]
                cmd_2 = msg_in.axes[7]   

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