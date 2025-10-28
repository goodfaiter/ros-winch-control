import threading

import math
import numpy as np
import rclpy
import time

from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup

from rclpy.action import ActionServer
from rclpy.action import ActionServer, CancelResponse, GoalResponse

from rclpy.node import Node

from std_msgs.msg import Float32, Float64MultiArray, String
from winch_control_interfaces.action import Morph
from winch_control_interfaces.srv import SetFloat32, GetFloat32

from sensor_msgs.msg import Imu
from geometry_msgs.msg import Vector3Stamped

from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from tf2_geometry_msgs.tf2_geometry_msgs import do_transform_vector3



class Hysteresis:
    def __init__(self, low_threshold, high_threshold):
        if low_threshold >= high_threshold:
            raise ValueError("Low threshold must be less than high threshold")
        self.low_threshold = low_threshold
        self.high_threshold = high_threshold
        self.state = False

    def update(self, measurement):
        if measurement >= self.high_threshold and not self.state:
            self.state = True
        elif measurement <= self.low_threshold and self.state:
            self.state = False
        return self.state



class Shape():
    TENDON_LENGTH_WHEN_CIRCLE_IN_METERS=2.20
    TENDON_LENGTH_WHEN_CLOSING_IN_METERS=1.15
    TENDON_LENGTH_WHEN_CLOSED_IN_METERS=1.15
    TENDON_LENGTH_LONG_WHEN_OPENEND_IN_METERS=2.65
    TENDON_LENGTH_SHORT_WHEN_OPENEND_IN_METERS=1.3

    tendon_lengths = {"front_back": [],
                      "left_right": []}

class Sphere(Shape):
    def __init__(self):
        super().__init__()
        self.tendon_lengths = {"front_back": [self.TENDON_LENGTH_WHEN_CLOSING_IN_METERS, self.TENDON_LENGTH_WHEN_CLOSED_IN_METERS],
                               "left_right": [self.TENDON_LENGTH_WHEN_CLOSING_IN_METERS, self.TENDON_LENGTH_WHEN_CLOSED_IN_METERS]}

class Circle(Shape):
    def __init__(self):
        super().__init__()
        self.tendon_lengths = {"front_back": [self.TENDON_LENGTH_WHEN_CIRCLE_IN_METERS],
                               "left_right": [self.TENDON_LENGTH_WHEN_CIRCLE_IN_METERS]}

class Rover(Shape):
    def __init__(self):
        super().__init__()
        self.tendon_lengths = {"front_back": [self.TENDON_LENGTH_WHEN_CLOSING_IN_METERS, self.TENDON_LENGTH_LONG_WHEN_OPENEND_IN_METERS],
                               "left_right": [self.TENDON_LENGTH_WHEN_CLOSING_IN_METERS, self.TENDON_LENGTH_SHORT_WHEN_OPENEND_IN_METERS]}

class Calibrate(Shape):
    def __init__(self):
        super().__init__()
        self.tendon_lengths = {"front_back": [self.TENDON_LENGTH_WHEN_CIRCLE_IN_METERS+0.02, self.TENDON_LENGTH_WHEN_CIRCLE_IN_METERS]*2,
                               "left_right": [self.TENDON_LENGTH_WHEN_CIRCLE_IN_METERS+0.02, self.TENDON_LENGTH_WHEN_CIRCLE_IN_METERS]*2}


class Tendon():
    def __init__(self, node, calibration_service, length_topic, motor_channel, direction):
        self.current_length = None
        self.desired_length = None
        self.error = None

        self.motor_channel = motor_channel
        self.direction = direction

        self.client = node.create_client(SetFloat32, calibration_service)
        self.client_future = []

        self.subscriber = node.create_subscription(Float32, length_topic, self.callback, qos_profile=rclpy.qos.qos_profile_sensor_data, callback_group=MutuallyExclusiveCallbackGroup())

    def callback(self, msg):
        self.current_length = msg.data

    def update_error(self):
        self.error =  self.desired_length - self.current_length 


class TendonControlNode(Node):

    TOLERANCE = 0.01

    def __init__(self):
        super().__init__('tendon_control_node')

        self.tendons = {"front_back": Tendon(self,'tendon_length_node_1/calibrate','/tendon_length_node_1/tendon_length', motor_channel=1, direction=-1.0), 
                        "left_right": Tendon(self,'tendon_length_node_2/calibrate','/tendon_length_node_2/tendon_length', motor_channel=0, direction=1.0)}
        
        self.command_publisher = self.create_publisher(Float64MultiArray, '/joint_group_velocity_controller/commands', 1)
        self.shape_publisher = self.create_publisher(String, '~/shape', 10)

        self.get_logger().info('Tendons initialized.')

        reentrant_callback_group = ReentrantCallbackGroup()

        self._goal_handle = None
        self._goal_lock = threading.Lock()
        self._action_server = ActionServer(
            self,
            Morph,
            '/morph',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            handle_accepted_callback=self.handle_accepted_callback,
            callback_group=reentrant_callback_group)

        self.create_subscription(Float64MultiArray, '/set_tendon_length/manual', self.set_tendon_length_manual_callback, qos_profile=rclpy.qos.qos_profile_sensor_data, callback_group=reentrant_callback_group)


    def destroy(self):
        self._action_server.destroy()
        super().destroy_node()


    def calibrate_tendons(self):
        for _, tendon in self.tendons.items():
            tendon.client_future.append(tendon.client.call_async(SetFloat32.Request(data=Shape.TENDON_LENGTH_WHEN_CIRCLE_IN_METERS)))


    def set_tendon_length_manual_callback(self, msg):
        with self._goal_lock:
            if self._goal_handle is not None and self._goal_handle.is_active:
                try:
                    self._goal_handle.abort()
                except Exception as ex:
                    self.get_logger().info(f"A: Failed to abort goal: {ex}%")
        command = [0.0, 0.0]
        command[self.tendons['front_back'].motor_channel] = msg.data[0] * self.tendons['front_back'].direction
        command[self.tendons['left_right'].motor_channel] = msg.data[1] * self.tendons['left_right'].direction
        command_msg = Float64MultiArray(data=command)
        self.command_publisher.publish(command_msg)


    def update_errors(self):
        for _, tendon in self.tendons.items():
            tendon.update_error()


    def is_close_to_setpoint(self, tolerance):
        return all(abs(tendon.error) < tolerance for _, tendon in self.tendons.items())


    def is_close_to_goal_shape(self, goal_shape, shape, tolerance):
        if goal_shape == "circle" or goal_shape == "sphere" or goal_shape == "rover":
            if (abs(self.tendons["front_back"].current_length - shape.tendon_lengths["front_back"][-1]) < tolerance and
                abs(self.tendons["left_right"].current_length - shape.tendon_lengths["left_right"][-1]) < tolerance):
                self.get_logger().info(f"Shape: {goal_shape}")
                return True

        return False


    def publish_zero_command(self):
        command_msg = Float64MultiArray(data=[0.0, 0.0])
        self.command_publisher.publish(command_msg)


    def determine_shape(self, shape_request):
        shape_mapping = {
            Morph.Goal.SPHERE: Sphere,
            Morph.Goal.ROVER: Rover,
            Morph.Goal.CIRCLE: Circle,
            Morph.Goal.CALIBRATE: Calibrate,
        }

        shape_class = shape_mapping.get(shape_request)
        if shape_class:
            return shape_class()
        else:
            self.get_logger().error('Unknown shape.')
            return Shape()  # Default


    def goal_callback(self, goal_request):
        """Accept or reject a client request to begin an action."""
        if any(tendon.current_length is None for _, tendon in self.tendons.items()):
            return GoalResponse.REJECT
        else:
            return GoalResponse.ACCEPT


    def handle_accepted_callback(self, goal_handle):

        with self._goal_lock:
            if self._goal_handle is not None and self._goal_handle.is_active:
                try:                   
                    self._goal_handle.abort()
                except Exception as ex:
                    self.get_logger().info(f"B: Failed to abort goal: {ex}%")

            self._goal_handle = goal_handle

        self.get_logger().info(f"New goal accepted: {goal_handle.request.to}")
        goal_handle.execute()



    def execute_callback(self, goal_handle):
        
        self.shape_publisher.publish(String(data=Morph.Goal.MORPHING))

        result = Morph.Result()
        result.shape = Morph.Goal.UNKNOWN

        shape = self.determine_shape(goal_handle.request.to)

        if goal_handle.request.to == Morph.Goal.CALIBRATE:
            self.calibrate_tendons()

        if not self.is_close_to_goal_shape(goal_handle.request.to, shape, self.TOLERANCE):
            
            for index, (desired_length_front_back, desired_length_left_right) in enumerate(zip(shape.tendon_lengths["front_back"],shape.tendon_lengths["left_right"])):               
                self.tendons["front_back"].desired_length = desired_length_front_back if desired_length_front_back > 0.0 else 0.0
                self.tendons["left_right"].desired_length = desired_length_left_right if desired_length_left_right > 0.0 else 0.0

                while rclpy.ok() : 

                    self.update_errors()

                    if not goal_handle.is_active or goal_handle.is_cancel_requested:
                        break

                    if self._goal_handle.goal_id != goal_handle.goal_id:
                        self.get_logger().info(f"Goal handle mismatch, aborted: {self._goal_handle.goal_id} vs. {goal_handle.goal_id}")
                        # self.shape_publisher.publish(String(data=result.shape))
                        goal_handle.abort()
                        return result

                    if self.is_close_to_setpoint(self.TOLERANCE):
                        break
                
                    p_gain = 25.0
                    command = [0.0, 0.0]
                    for _, tendon in self.tendons.items():
                        command[tendon.motor_channel] = tendon.direction * tendon.error * p_gain 
                    command_msg = Float64MultiArray(data=command)
                    self.command_publisher.publish(command_msg)

                    time.sleep(0.1)

                if not goal_handle.is_active or goal_handle.is_cancel_requested:
                    break

                feedback_msg = Morph.Feedback()
                feedback_msg.progress = (index+1)/len(shape.tendon_lengths["front_back"])*100.0

                goal_handle.publish_feedback(feedback_msg)
                self.get_logger().info(f"Morphing: {feedback_msg.progress}%")


        self.publish_zero_command()

        if goal_handle.is_active and not goal_handle.is_cancel_requested:
            result.shape = goal_handle.request.to
            try:
                goal_handle.succeed()
                self.shape_publisher.publish(String(data=result.shape))
            except Exception as ex:
                self.get_logger().info(f"B: Failed to update goal: {ex}%")

        elif goal_handle.is_cancel_requested:
                goal_handle.canceled()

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
