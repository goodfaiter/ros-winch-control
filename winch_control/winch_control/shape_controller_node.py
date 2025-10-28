import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Joy
from std_msgs.msg import Float64MultiArray

from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus

from winch_control_interfaces.action import Morph 


class NoodleInterfaceNode(Node):

    def __init__(self):
        super().__init__('noodle_interface_node')
        self.publish_zero_command = True

        self.subscription = self.create_subscription(Joy, 'joy', self.listener_callback, 10)
        self.subscription
        self.publisher = self.create_publisher(Float64MultiArray, '/set_tendon_length/manual', 10)

        self.action_client = ActionClient(self, Morph, '/morph')
        self.get_logger().info('Waiting for action server...')
        self.action_client.wait_for_server()
        self.get_logger().info('Action server found.')


    # def goal_response_callback(self, future):
    #     goal_handle = future.result()
    #     if not goal_handle.accepted:
    #         return

    #     self._get_result_future = goal_handle.get_result_async()
    #     # self._get_result_future.add_done_callback(self.get_result_callback)


    # def get_result_callback(self, future):
    #     result = future.result().result
    #     status = future.result().status
    #     if status == GoalStatus.STATUS_SUCCEEDED:
    #         self.get_logger().info(f"Morphed to: {result.shape}")
        # else:
        #     self.get_logger().info('Goal failed with status: {0}'.format(status))


    def send_goal(self, shape):
        goal_msg = Morph.Goal(to=shape)
        # self._send_goal_future = self.action_client.send_goal_async(goal_msg, feedback_callback=self.feedback_callback)
        self._send_goal_future = self.action_client.send_goal_async(goal_msg)
        # self._send_goal_future.add_done_callback(self.goal_response_callback)


    def listener_callback(self, msg_in):
        L1=4
        L2=6
        X=0
        Δ=2
        O=1

        if msg_in.buttons[L1]: 
            if msg_in.buttons[L2] and msg_in.buttons[O]:
                self.send_goal(Morph.Goal.CALIBRATE)
            elif msg_in.buttons[L2] and msg_in.buttons[Δ]:
                self.send_goal(Morph.Goal.NARROW)
            elif msg_in.buttons[Δ]: 
                self.send_goal(Morph.Goal.ROVER)
            elif msg_in.buttons[X]: 
                self.send_goal(Morph.Goal.SPHERE)
            elif msg_in.buttons[O]: 
                self.send_goal(Morph.Goal.CIRCLE)
            self.publish_zero_command = False

        elif msg_in.buttons[X] or msg_in.buttons[1] or msg_in.buttons[3] or msg_in.buttons[Δ] or msg_in.axes[6] or msg_in.axes[7]:
            cmd_1_close = -1.0
            cmd_2_close = -1.0
            cmd_1_open = 1.0
            cmd_2_open = 1.0

            if msg_in.buttons[X]:
                cmd_1 = cmd_1_close
                cmd_2 = cmd_2_close
            elif msg_in.buttons[O]:
                cmd_1 = cmd_1_open
                cmd_2 = cmd_2_close            
            elif msg_in.buttons[3]:
                cmd_1 = cmd_1_close
                cmd_2 = cmd_2_open    
            elif msg_in.buttons[Δ]:
                cmd_1 = cmd_1_open
                cmd_2 = cmd_2_open  
            else: 
                cmd_1 = msg_in.axes[7]
                cmd_2 = msg_in.axes[6]   

            msg_out = Float64MultiArray()
            msg_out.data = [cmd_1, cmd_2]
            self.publisher.publish(msg_out)
            self.publish_zero_command = True

        elif self.publish_zero_command:
            msg_out = Float64MultiArray()
            msg_out.data = [0.0, 0.0]
            self.publisher.publish(msg_out)


def main(args=None):
    rclpy.init(args=args)

    noodle_interface_node = NoodleInterfaceNode()

    try:
        rclpy.spin(noodle_interface_node)
    except KeyboardInterrupt:
        pass

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    noodle_interface_node.destroy_node()
    rclpy.try_shutdown()

if __name__ == '__main__':
    main()