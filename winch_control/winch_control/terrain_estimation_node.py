#!/usr/bin/python3

import math
import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor

from std_msgs.msg import Float32, String
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Vector3Stamped
from winch_control_interfaces.srv import GetFloat32
from winch_control_interfaces.action import Morph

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



class TerrainEstimationNode(Node):


    def __init__(self):
        super().__init__('terrain_estimation_node')

        self.slope_estimates = 20*[0]
        self.is_on_slope_hysteresis = Hysteresis(0.15, 0.5)
        self.is_rolling_hysteresis = Hysteresis(0.05, 0.1)
        self.is_rover = False
        self.is_morphing = False
        self.can_robot_roll = False

        self.imu_transform = self.get_imu_transform()

        self.var_publisher = self.create_publisher(Float32, '~/slope_estimate_var', rclpy.qos.qos_profile_sensor_data)
        self.mean_publisher = self.create_publisher(Float32, '~/slope_estimate_mean', rclpy.qos.qos_profile_sensor_data)
        self.can_robot_roll_publisher = self.create_publisher(Float32, '~/can_robot_roll', rclpy.qos.qos_profile_sensor_data)

        self.create_subscription(Imu, '/imu/data', self.imu_callback, qos_profile=rclpy.qos.qos_profile_sensor_data)
        self.create_subscription(String, '/tendon_controller_node/shape', self.shape_callback, 3)

        self.slope_estimation_srv = self.create_service(GetFloat32, '~/can_robot_roll', self.service_callback)


    def shape_callback(self, msg):
        self.is_rover = msg.data == Morph.Goal.ROVER
        if not msg.data == Morph.Goal.UNKNOWN:
            self.is_morphing = msg.data == Morph.Goal.MORPHING

    def service_callback(self, request, response):
        response.data=float(self.can_robot_roll)
        return response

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
        
        transformed_linear_acceleration = do_transform_vector3(Vector3Stamped(header=msg.header,vector=msg.linear_acceleration), self.imu_transform).vector
        acc_x = transformed_linear_acceleration.x
        acc_y = transformed_linear_acceleration.y
        acc_z = transformed_linear_acceleration.z

        slope = math.atan2(math.sqrt(acc_x*acc_x+acc_y*acc_y), acc_z)

        self.slope_estimates.pop(0)
        self.slope_estimates.append(slope)

        mean = np.mean(self.slope_estimates)
        is_on_slope = self.is_on_slope_hysteresis.update(mean)
        
        var = np.var(self.slope_estimates)
        is_rolling = self.is_rolling_hysteresis.update(var)
        
        if not self.is_morphing:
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

        self.mean_publisher.publish(Float32(data=mean))
        self.var_publisher.publish(Float32(data=var))
        self.can_robot_roll_publisher.publish(Float32(data=float(self.can_robot_roll)))


def main(args=None):
    rclpy.init(args=args)

    terrain_estimation_node = TerrainEstimationNode()

    executor = MultiThreadedExecutor()
    
    try:
        rclpy.spin(terrain_estimation_node, executor=executor)
    except KeyboardInterrupt:
        pass

    rclpy.try_shutdown()

if __name__ == '__main__':
    main()
