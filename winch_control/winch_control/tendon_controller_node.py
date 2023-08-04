import rclpy

from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup

from rclpy.qos import QoSProfile, DurabilityPolicy

from rclpy.action import ActionServer

from rclpy.node import Node
from std_msgs.msg import Float32, Float64MultiArray
from winch_control_interfaces.action import ControlTendonLength

import time


class Tendon():
    def __init__(self):
        self.current_length = None
        self.desired_length = None
        self.error = None



class TendonControlNode(Node):

    def __init__(self):
        super().__init__('tendon_control_node')

        client_cb_group = ReentrantCallbackGroup()
        timer_cb_group = client_cb_group


        latching_qos = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
 

        self.create_subscription(Float32, '/tendon_length_node_1/tendon_length', self.tendon_length1_callback, qos_profile=latching_qos)
        self.create_subscription(Float32, '/tendon_length_node_2/tendon_length', self.tendon_length2_callback, qos_profile=latching_qos)

        self.command_publisher = self.create_publisher(Float64MultiArray, '/joint_group_velocity_controller/commands', 1)

        self.tendons = [Tendon(), Tendon()]

        self.action_server = ActionServer(
            self,
            ControlTendonLength,
            '/set_tendon_length',
            execute_callback=self.execute_callback,
            callback_group=client_cb_group
        )
        self.goal_tolerance = 0.5 # todo put in action

        self.p_gain = 1.0
        self.timer = self.create_timer(0.1, self.controller_callback, callback_group=timer_cb_group)




    def tendon_length1_callback(self, msg):
        self.tendons[0].current_length = msg.data
        self.get_logger().info(f"tendon 1 received")


    def tendon_length2_callback(self, msg):
        self.tendons[1].current_length = msg.data
        self.get_logger().info(f"tendon 2 received")


    def calculate_errors(self):
        for tendon in self.tendons:
            if tendon.desired_length is not None and tendon.current_length is not None:
                tendon.error =  tendon.current_length - tendon.desired_length
            else: 
                return False
        return True


    def controller_callback(self):
        if self.calculate_errors():
            command_msg = Float64MultiArray()
            command_msg.data = [tendon.error * self.p_gain for tendon in self.tendons]           
            self.command_publisher.publish(command_msg)


    def is_close_to_setpoint(self):
        return abs(self.tendons[0].error) < self.goal_tolerance and abs(self.tendons[1].error) < self.goal_tolerance


    def execute_callback(self, goal_handle):
        
        self.tendons[0].desired_length = goal_handle.request.tendon1_desired_length
        self.tendons[1].desired_length = goal_handle.request.tendon2_desired_length


        if not self.calculate_errors():
            goal_handle.aborted()
            
        else:
            while not self.is_close_to_setpoint():           
                feedback_msg = ControlTendonLength.Feedback()

                feedback_msg.tendon1_error = self.tendons[0].error
                feedback_msg.tendon2_error = self.tendons[1].error
                goal_handle.publish_feedback(feedback_msg)

                time.sleep(1.0)

            goal_handle.succeed()

        return ControlTendonLength.Result()



def main(args=None):
    rclpy.init(args=args)

    tendon_control_node = TendonControlNode()

    executor = MultiThreadedExecutor()
    executor.add_node(tendon_control_node)

    try:
        tendon_control_node.get_logger().info('Beginning client, shut down with CTRL-C')
        executor.spin()
    except KeyboardInterrupt:
        tendon_control_node.get_logger().info('Keyboard interrupt, shutting down.\n')

    tendon_control_node.destroy_node()

    rclpy.shutdown()

if __name__ == '__main__':
    main()
