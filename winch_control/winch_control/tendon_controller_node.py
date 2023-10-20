import threading
import rclpy

from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup

from rclpy.action import ActionServer
from rclpy.action import ActionServer, CancelResponse, GoalResponse

from rclpy.node import Node

from std_msgs.msg import Float32, Float64MultiArray
from winch_control_interfaces.action import Morph
from winch_control_interfaces.srv import SetFloat32

import time


class Tendon():
    def __init__(self):
        self.current_length = None
        self.desired_length = None
        self.error = None


class TendonControlNode(Node):

    TENDON_LENGTH_WHEN_CIRCLE_IN_METERS=2.20
    TENDON_LENGTH_WHEN_CLOSING_IN_METERS=1.15
    TENDON_LENGTH_WHEN_CLOSED_IN_METERS=0.9
    TENDON_LENGTH_LONG_WHEN_OPENEND_IN_METERS=2.8
    TENDON_LENGTH_SHORT_WHEN_OPENEND_IN_METERS=1.35

    TOLERANCE = 0.01

    def __init__(self):
        super().__init__('tendon_control_node')

        self.create_subscription(Float32, '/tendon_length_node_1/tendon_length', self.tendon_length1_callback, 3)
        self.create_subscription(Float32, '/tendon_length_node_2/tendon_length', self.tendon_length2_callback, 3)

        self.tendon1_motor_channel = 1
        self.tendon2_motor_channel = 0
        self.command_publisher = self.create_publisher(Float64MultiArray, '/joint_group_velocity_controller/commands', 1)

        self.tendons = [Tendon(), Tendon()]
        self.client1 = self.create_client(SetFloat32, 'tendon_length_node_1/calibrate')
        self.client2 = self.create_client(SetFloat32, 'tendon_length_node_2/calibrate')
        self.client_futures = []
        self.get_logger().info('Services found.')

        self._goal_handle = None
        self._goal_lock = threading.Lock()
        self._action_server = ActionServer(
            self,
            Morph,
            '/morph',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            handle_accepted_callback=self.handle_accepted_callback,
            callback_group=ReentrantCallbackGroup())

        self.create_subscription(Float64MultiArray, '/set_tendon_length/manual', self.set_tendon_length_manual_callback, 3)


    def destroy(self):
        self._action_server.destroy()
        super().destroy_node()


    def calibrate_tendons(self):
        self.client_futures.append(self.client1.call_async(SetFloat32.Request(data=self.TENDON_LENGTH_WHEN_CIRCLE_IN_METERS)))
        self.client_futures.append(self.client2.call_async(SetFloat32.Request(data=self.TENDON_LENGTH_WHEN_CIRCLE_IN_METERS)))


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

        if goal_handle.request.to == Morph.Goal.SPHERE:
            tendon1_lengths = [self.TENDON_LENGTH_WHEN_CLOSING_IN_METERS, self.TENDON_LENGTH_WHEN_CLOSED_IN_METERS]
            tendon2_lengths = [self.TENDON_LENGTH_WHEN_CLOSING_IN_METERS, self.TENDON_LENGTH_WHEN_CLOSED_IN_METERS]     

        elif goal_handle.request.to == Morph.Goal.ROVER:
            tendon1_lengths = [self.TENDON_LENGTH_WHEN_CLOSING_IN_METERS, self.TENDON_LENGTH_LONG_WHEN_OPENEND_IN_METERS]
            tendon2_lengths = [self.TENDON_LENGTH_WHEN_CLOSING_IN_METERS, self.TENDON_LENGTH_SHORT_WHEN_OPENEND_IN_METERS]

        elif goal_handle.request.to == Morph.Goal.CIRCLE:
            tendon1_lengths = [self.TENDON_LENGTH_WHEN_CIRCLE_IN_METERS]
            tendon2_lengths = [self.TENDON_LENGTH_WHEN_CIRCLE_IN_METERS]

        elif goal_handle.request.to == Morph.Goal.CALIBRATE:
            self.calibrate_tendons()
            tendon1_lengths = [self.TENDON_LENGTH_WHEN_CIRCLE_IN_METERS+0.02, self.TENDON_LENGTH_WHEN_CIRCLE_IN_METERS]*2
            tendon2_lengths = [self.TENDON_LENGTH_WHEN_CIRCLE_IN_METERS+0.02, self.TENDON_LENGTH_WHEN_CIRCLE_IN_METERS]*2
        
        else:
            self.get_logger().error('Unknown shape.')
            tendon1_lengths = []
            tendon2_lengths = []

        result = Morph.Result()

        for index, (desired_tendon1_length, desired_tendon2_length) in enumerate(zip(tendon1_lengths,tendon2_lengths)):
            self.tendons[self.tendon1_motor_channel].desired_length = desired_tendon1_length if desired_tendon1_length > 0.0 else 0.0
            self.tendons[self.tendon2_motor_channel].desired_length = desired_tendon2_length if desired_tendon2_length > 0.0 else 0.0

            while rclpy.ok(): 

                result.shape = Morph.Goal.UNKNOWN

                if not goal_handle.is_active:
                    # self.get_logger().info('Goal aborted')
                    return result

                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    # self.get_logger().info('Goal canceled')
                    return result
                
                self.update_errors()

                p_gain = 25.0
                command_msg = Float64MultiArray(data=[tendon.error * p_gain for tendon in self.tendons])
                self.command_publisher.publish(command_msg)

                if self.is_close_to_setpoint(self.TOLERANCE):
                    break

                time.sleep(0.1)

            feedback_msg = Morph.Feedback()
            feedback_msg.progress = (index+1)/len(tendon1_lengths)*100.0
            goal_handle.publish_feedback(feedback_msg)

        command_msg = Float64MultiArray(data=[0.0, 0.0])
        self.command_publisher.publish(command_msg)

        if goal_handle.is_active:
            if goal_handle.request.to == Morph.Goal.SPHERE:
                result.shape = Morph.Goal.SPHERE
            elif goal_handle.request.to == Morph.Goal.ROVER:
                result.shape = Morph.Goal.ROVER
            elif goal_handle.request.to == Morph.Goal.CIRCLE:
                result.shape = Morph.Goal.CIRCLE
            elif goal_handle.request.to == Morph.Goal.CALIBRATE:
                result.shape = Morph.Goal.CALIBRATE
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
