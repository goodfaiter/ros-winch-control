import threading

import math
import numpy as np
import rclpy

from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup

from rclpy.action import ActionServer
from rclpy.action import ActionServer, CancelResponse, GoalResponse

from rclpy.node import Node

from std_msgs.msg import Float32, Float64MultiArray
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
    TENDON_LENGTH_WHEN_CLOSED_IN_METERS=0.9
    TENDON_LENGTH_LONG_WHEN_OPENEND_IN_METERS=2.8
    TENDON_LENGTH_SHORT_WHEN_OPENEND_IN_METERS=1.35

    tendon1_lengths = []
    tendon2_lengths = []

class Sphere(Shape):
    def __init__(self):
        super().__init__()
        self.tendon1_lengths = [self.TENDON_LENGTH_WHEN_CLOSING_IN_METERS, self.TENDON_LENGTH_WHEN_CLOSED_IN_METERS]
        self.tendon2_lengths = [self.TENDON_LENGTH_WHEN_CLOSING_IN_METERS, self.TENDON_LENGTH_WHEN_CLOSED_IN_METERS]     

class Circle(Shape):
    def __init__(self):
        super().__init__()
        self.tendon1_lengths = [self.TENDON_LENGTH_WHEN_CIRCLE_IN_METERS]
        self.tendon2_lengths = [self.TENDON_LENGTH_WHEN_CIRCLE_IN_METERS]

class Rover(Shape):
    def __init__(self):
        super().__init__()
        self.tendon1_lengths = [self.TENDON_LENGTH_WHEN_CLOSING_IN_METERS, self.TENDON_LENGTH_LONG_WHEN_OPENEND_IN_METERS]
        self.tendon2_lengths = [self.TENDON_LENGTH_WHEN_CLOSING_IN_METERS, self.TENDON_LENGTH_SHORT_WHEN_OPENEND_IN_METERS]

class Calibrate(Shape):
    def __init__(self):
        super().__init__()
        self.tendon1_lengths = [self.TENDON_LENGTH_WHEN_CIRCLE_IN_METERS+0.02, self.TENDON_LENGTH_WHEN_CIRCLE_IN_METERS]*2
        self.tendon2_lengths = [self.TENDON_LENGTH_WHEN_CIRCLE_IN_METERS+0.02, self.TENDON_LENGTH_WHEN_CIRCLE_IN_METERS]*2

class Tendon():
    def __init__(self):
        self.current_length = None
        self.desired_length = None
        self.error = None



class TendonControlNode(Node):

    TOLERANCE = 0.01

    def __init__(self):
        super().__init__('tendon_control_node')

        self.rate = self.create_rate(10)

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



        self.imu_transform = self.get_imu_transform()

        self.var_publisher = self.create_publisher(Float32, '~/slope_estimate_var', rclpy.qos.qos_profile_sensor_data)
        self.mean_publisher = self.create_publisher(Float32, '~/slope_estimate_mean', rclpy.qos.qos_profile_sensor_data)
        self.can_robot_roll_publisher = self.create_publisher(Float32, '~/can_robot_roll', rclpy.qos.qos_profile_sensor_data)

        self.slope_estimates = 20*[0]
        self.is_on_slope_hysteresis = Hysteresis(0.15, 0.5)
        self.is_rolling_hysteresis = Hysteresis(0.05, 0.1)
        self.is_rover = False
        self.can_robot_roll = False

        self.create_subscription(Imu, '/imu/data', self.imu_callback, 3)
        self.slope_estimation_srv = self.create_service(GetFloat32, '~/get_slope_estimate', self.service_callback)


    def service_callback(self, request, response):
        self.response.data=float(self.can_robot_roll)
        

    def get_imu_transform(self):

        tf_buffer = Buffer()
        tf_listener = TransformListener(tf_buffer, self, spin_thread = True)

        from_frame_rel = "imu_link"
        to_frame_rel = "base_link"

        try:
            transform = tf_buffer.lookup_transform(
                to_frame_rel,
                from_frame_rel,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=10.0))
            return transform

        except TransformException as ex:
            self.get_logger().info(
                f'Could not transform {to_frame_rel} to {from_frame_rel}: {ex}')
            return



    def imu_callback(self, msg):
        
        # acc_x = msg.linear_acceleration.x
        # acc_y = msg.linear_acceleration.y
        # acc_z = msg.linear_acceleration.z

        transformed_linear_acceleration = do_transform_vector3(Vector3Stamped(header=msg.header,vector=msg.linear_acceleration), self.imu_transform).vector
        acc_x = transformed_linear_acceleration.x
        acc_y = transformed_linear_acceleration.y
        acc_z = transformed_linear_acceleration.z

        slope = math.atan2(math.sqrt(acc_x*acc_x+acc_y*acc_y), acc_z)

        self.slope_estimates.pop(0)
        self.slope_estimates.append(slope)

        mean = np.mean(self.slope_estimates)
        self.mean_publisher.publish(Float32(data=mean))

        is_on_slope = self.is_on_slope_hysteresis.update(mean)
        
        var = np.var(self.slope_estimates)
        self.var_publisher.publish(Float32(data=var))

        is_rolling = self.is_rolling_hysteresis.update(var)
        
        if not is_on_slope:
            self.can_robot_roll = False
        else: # is_on_slope                        
            if self.is_rover:
                self.can_robot_roll = True
            else: # not is_rover
                if is_rolling:
                    self.can_robot_roll = True
                else:
                    self.can_robot_roll = False

        self.can_robot_roll_publisher.publish(Float32(data=float(self.can_robot_roll)))



    def destroy(self):
        self._action_server.destroy()
        super().destroy_node()


    def calibrate_tendons(self):
        self.client_futures.append(self.client1.call_async(SetFloat32.Request(data=Shape.TENDON_LENGTH_WHEN_CIRCLE_IN_METERS)))
        self.client_futures.append(self.client2.call_async(SetFloat32.Request(data=Shape.TENDON_LENGTH_WHEN_CIRCLE_IN_METERS)))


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


    def is_close_to_goal_shape(self, goal_shape, shape, tolerance):
        if goal_shape == "circle" or goal_shape == "sphere" or goal_shape == "rover":
            if (abs(self.tendons[self.tendon1_motor_channel].current_length - shape.tendon1_lengths[-1]) < tolerance and
                abs(self.tendons[self.tendon2_motor_channel].current_length - shape.tendon2_lengths[-1]) < tolerance):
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
        if self.tendons[self.tendon1_motor_channel].current_length is None or self.tendons[self.tendon2_motor_channel].current_length is None:
            return GoalResponse.REJECT
        else:
            return GoalResponse.ACCEPT


    def handle_accepted_callback(self, goal_handle):
        with self._goal_lock:
            # This server only allows one goal at a time
            if self._goal_handle is not None and self._goal_handle.is_active:
                try:
                    self._goal_handle.abort()
                except Exception as ex:
                    self.get_logger().info(f"A: Failed to update goal: {ex}%")

            self._goal_handle = goal_handle

        self.get_logger().info(f"New goal accepted: {goal_handle.request.to}")

        goal_handle.execute()




    def execute_callback(self, goal_handle):
        
        shape = self.determine_shape(goal_handle.request.to)

        if goal_handle.request.to == Morph.Goal.CALIBRATE:
            self.calibrate_tendons()

        result = Morph.Result()
        result.shape = Morph.Goal.UNKNOWN

        if not self.is_close_to_goal_shape(goal_handle.request.to, shape, self.TOLERANCE):
            
            for index, (desired_tendon1_length, desired_tendon2_length) in enumerate(zip(shape.tendon1_lengths,shape.tendon2_lengths)):
                self.tendons[self.tendon1_motor_channel].desired_length = desired_tendon1_length if desired_tendon1_length > 0.0 else 0.0
                self.tendons[self.tendon2_motor_channel].desired_length = desired_tendon2_length if desired_tendon2_length > 0.0 else 0.0

                while rclpy.ok() : 

                    self.update_errors()

                    if not goal_handle.is_active or goal_handle.is_cancel_requested:
                        break

                    if self.is_close_to_setpoint(self.TOLERANCE):
                        break
                
                    p_gain = 25.0
                    command_msg = Float64MultiArray(data=[tendon.error * p_gain for tendon in self.tendons])
                    self.command_publisher.publish(command_msg)

                    self.rate.sleep()

                if not goal_handle.is_active or goal_handle.is_cancel_requested:
                    break

                feedback_msg = Morph.Feedback()
                feedback_msg.progress = (index+1)/len(shape.tendon1_lengths)*100.0

                goal_handle.publish_feedback(feedback_msg)
                self.get_logger().info(f"Morphing: {feedback_msg.progress}%")


        self.publish_zero_command()

        if goal_handle.is_active and not goal_handle.is_cancel_requested:
            result.shape = goal_handle.request.to
            self.is_rover = goal_handle.request.to == Morph.Goal.ROVER
            self.get_logger().info(f"is_rover: {self.is_rover}%")

            try:
                goal_handle.succeed()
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
