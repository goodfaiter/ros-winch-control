import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Joy
from std_msgs.msg import Float64MultiArray

from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus

from winch_control_interfaces.action import ControlTendonLength 
from winch_control_interfaces.srv import SetFloat32




class NoodleInterfaceNode(Node):

    TENDON_LENGTH_WHEN_CIRCLE_IN_METERS=2.20
    TENDON_LENGTH_WHEN_CLOSING_IN_METERS=1.15
    TENDON_LENGTH_WHEN_CLOSED_IN_METERS=0.9
    TENDON_LENGTH_LONG_WHEN_OPENEND_IN_METERS=2.8
    TENDON_LENGTH_SHORT_WHEN_OPENEND_IN_METERS=1.35

    def __init__(self):
        super().__init__('noodle_interface_node')
        self.subscription = self.create_subscription(Joy, 'joy', self.listener_callback, 10)
        self.subscription
        self.publisher = self.create_publisher(Float64MultiArray, '/set_tendon_length/manual', 10)

        self.action_client = ActionClient(self, ControlTendonLength, '/set_tendon_length')
        self.get_logger().info('Waiting for action server...')
        self.action_client.wait_for_server()
        self.get_logger().info('Action server found.')

        self.client1 = self.create_client(SetFloat32, 'tendon_length_node_1/calibrate')
        self.client2 = self.create_client(SetFloat32, 'tendon_length_node_2/calibrate')
        self.client_futures = []
        self.get_logger().info('Services found.')


    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            return

        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)


    def feedback_callback(self, feedback):
        self.get_logger().info(f"Morphing: {feedback.feedback.progress}%")


    def get_result_callback(self, future):
        result = future.result().result
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f"Tendon goal reached: {result.tendon1_length}, {result.tendon2_length}")
        # else:
        #     self.get_logger().info('Goal failed with status: {0}'.format(status))


    def send_goal(self, morphing):
        if morphing == "fold":
            sequence = {
                "tendon1_lengths": [self.TENDON_LENGTH_WHEN_CLOSING_IN_METERS, self.TENDON_LENGTH_WHEN_CLOSED_IN_METERS], 
                "tendon2_lengths": [self.TENDON_LENGTH_WHEN_CLOSING_IN_METERS, self.TENDON_LENGTH_WHEN_CLOSED_IN_METERS]
            }
        elif morphing == "unfold":
            sequence = {
                "tendon1_lengths": [self.TENDON_LENGTH_WHEN_CLOSING_IN_METERS, self.TENDON_LENGTH_LONG_WHEN_OPENEND_IN_METERS], 
                "tendon2_lengths": [self.TENDON_LENGTH_WHEN_CLOSING_IN_METERS, self.TENDON_LENGTH_SHORT_WHEN_OPENEND_IN_METERS]
            }
        elif morphing == "circle":
            sequence = {
                "tendon1_lengths": [self.TENDON_LENGTH_WHEN_CIRCLE_IN_METERS], 
                "tendon2_lengths": [self.TENDON_LENGTH_WHEN_CIRCLE_IN_METERS]
            }
        elif morphing == "calibrated":
            sequence = {
                "tendon1_lengths": [self.TENDON_LENGTH_WHEN_CIRCLE_IN_METERS+0.02, self.TENDON_LENGTH_WHEN_CIRCLE_IN_METERS]*2, 
                "tendon2_lengths": [self.TENDON_LENGTH_WHEN_CIRCLE_IN_METERS+0.02, self.TENDON_LENGTH_WHEN_CIRCLE_IN_METERS]*2
            }

        goal_msg = ControlTendonLength.Goal()
        goal_msg.tendon1_lengths = sequence["tendon1_lengths"]
        goal_msg.tendon2_lengths = sequence["tendon2_lengths"]

        self._send_goal_future = self.action_client.send_goal_async(goal_msg, feedback_callback=self.feedback_callback)
        self._send_goal_future.add_done_callback(self.goal_response_callback)


    def calibrate_tendons(self):
        self.client_futures.append(self.client1.call_async(SetFloat32.Request(data=self.TENDON_LENGTH_WHEN_CIRCLE_IN_METERS)))
        self.client_futures.append(self.client2.call_async(SetFloat32.Request(data=self.TENDON_LENGTH_WHEN_CIRCLE_IN_METERS)))


    def listener_callback(self, msg_in):
        L1=4
        L2=6
        X=0
        Δ=2
        O=1

        if msg_in.buttons[L1]: 
            if msg_in.buttons[L2] and msg_in.buttons[O]:
                self.calibrate_tendons()
                self.send_goal("calibrated")
            elif msg_in.buttons[Δ]: 
                self.send_goal("unfold")
            elif msg_in.buttons[X]: 
                self.send_goal("fold")
            elif msg_in.buttons[O]: 
                self.send_goal("circle")

        elif msg_in.buttons[X] or msg_in.buttons[1] or msg_in.buttons[3] or msg_in.buttons[Δ] or msg_in.axes[6] or msg_in.axes[7]:
            cmd_1_close = -1.0
            cmd_2_close = -1.0
            cmd_1_open = 1.0
            cmd_2_open = 1.0

            if msg_in.buttons[X]:
                cmd_1 = cmd_1_close
                cmd_2 = cmd_2_close
            elif msg_in.buttons[1]:
                cmd_1 = cmd_1_open
                cmd_2 = cmd_2_close            
            elif msg_in.buttons[3]:
                cmd_1 = cmd_1_close
                cmd_2 = cmd_2_open    
            elif msg_in.buttons[Δ]:
                cmd_1 = cmd_1_open
                cmd_2 = cmd_2_open  
            else: 
                cmd_1 = msg_in.axes[6]
                cmd_2 = msg_in.axes[7]   

            msg_out = Float64MultiArray()
            msg_out.data = [cmd_1, cmd_2]
            self.publisher.publish(msg_out)

        elif not msg_in.buttons[L1]:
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