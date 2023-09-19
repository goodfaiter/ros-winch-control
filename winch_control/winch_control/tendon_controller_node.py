import threading
import rclpy

from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup

from rclpy.action import ActionServer
from rclpy.action import ActionServer, CancelResponse, GoalResponse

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

        self.create_subscription(Float32, '/tendon_length_node_1/tendon_length', self.tendon_length1_callback, 3)
        self.create_subscription(Float32, '/tendon_length_node_2/tendon_length', self.tendon_length2_callback, 3)

        self.tendon1_motor_channel = 1
        self.tendon2_motor_channel = 0
        self.command_publisher = self.create_publisher(Float64MultiArray, '/joint_group_velocity_controller/commands', 1)

        self.tendons = [Tendon(), Tendon()]

        self._goal_handle = None
        self._goal_lock = threading.Lock()
        self._action_server = ActionServer(
            self,
            ControlTendonLength,
            '/set_tendon_length',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            handle_accepted_callback=self.handle_accepted_callback,
            callback_group=ReentrantCallbackGroup())

        # self.timer = self.create_timer(0.1, self.controller_callback, callback_group=ReentrantCallbackGroup())
    
        self.create_subscription(Float64MultiArray, '/set_tendon_length/manual', self.set_tendon_length_manual_callback, 3)


    def destroy(self):
        self._action_server.destroy()
        super().destroy_node()


    def set_tendon_length_manual_callback(self, msg):
        if self._goal_handle is not None and self._goal_handle.is_active:
            self._goal_handle.abort()

        self.command_publisher.publish(msg)


    def tendon_length1_callback(self, msg):
        self.tendons[self.tendon1_motor_channel].current_length = msg.data

    def tendon_length2_callback(self, msg):
        self.tendons[self.tendon2_motor_channel].current_length = msg.data


    def update_errors(self):
        for tendon in self.tendons:
            tendon.error =  tendon.desired_length - tendon.current_length 
            
    def is_close_to_setpoint(self, tolerance):
        return all(abs(tendon.error) < tolerance for tendon in self.tendons)


    # def controller_callback(self):
    #     if self.update_errors():
    #         command_msg = Float64MultiArray()
    #         command_msg.data = [tendon.error * self.p_gain for tendon in self.tendons]           
    #         self.command_publisher.publish(command_msg)


    def goal_callback(self, goal_request):
        """Accept or reject a client request to begin an action."""
        # self.get_logger().info('Received goal request')
        if self.tendons[self.tendon1_motor_channel].current_length is None or self.tendons[self.tendon2_motor_channel].current_length is None:
            return GoalResponse.REJECT
        else:
            return GoalResponse.ACCEPT


    def handle_accepted_callback(self, goal_handle):
        with self._goal_lock:
            # This server only allows one goal at a time
            if self._goal_handle is not None and self._goal_handle.is_active:
                # self.get_logger().info('Aborting previous goal')
                self._goal_handle.abort()
            self._goal_handle = goal_handle

        goal_handle.execute()

 
    def execute_callback(self, goal_handle):
        result = ControlTendonLength.Result()

        for index, (desired_tendon1_length, desired_tendon2_length) in enumerate(zip(goal_handle.request.tendon1_lengths,goal_handle.request.tendon2_lengths)):
            self.tendons[self.tendon1_motor_channel].desired_length = desired_tendon1_length if desired_tendon1_length > 0.0 else 0.0
            self.tendons[self.tendon2_motor_channel].desired_length = desired_tendon2_length if desired_tendon2_length > 0.0 else 0.0
            tolerance = goal_handle.request.tolerance

            while rclpy.ok(): 
                if not goal_handle.is_active:
                    # self.get_logger().info('Goal aborted')
                    return result

                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    # self.get_logger().info('Goal canceled')
                    return result
                
                self.update_errors()

                result.tendon1_target_length = self.tendons[self.tendon1_motor_channel].current_length
                result.tendon2_target_length = self.tendons[self.tendon2_motor_channel].current_length

                p_gain = 25.0
                command_msg = Float64MultiArray(data=[tendon.error * p_gain for tendon in self.tendons])
                self.command_publisher.publish(command_msg)

                if self.is_close_to_setpoint(tolerance):
                    break

                time.sleep(0.1)

            feedback_msg = ControlTendonLength.Feedback()
            feedback_msg.progress = (index+1)/len(goal_handle.request.tendon1_lengths)*100.0
            goal_handle.publish_feedback(feedback_msg)

        command_msg = Float64MultiArray(data=[0.0, 0.0])
        self.command_publisher.publish(command_msg)

        if goal_handle.is_active:
            goal_handle.succeed()

        return result



def main(args=None):
    rclpy.init(args=args)

    tendon_control_node = TendonControlNode()

    executor = MultiThreadedExecutor()
    
    try:
        rclpy.spin(tendon_control_node, executor=executor)
    except KeyboardInterrupt:
        pass

    tendon_control_node.destroy()
    rclpy.try_shutdown()

if __name__ == '__main__':
    main()
