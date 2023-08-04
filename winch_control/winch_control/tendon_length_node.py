import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy

from std_msgs.msg import Float32

import yaml
import math


class TendonLengthNode(Node):

    def __init__(self):
        super().__init__('tendon_length_node')
        
        self.write_to_file_threshold = 0.02

        self.declare_parameter('file_path', '/tmp/tendon_length.yaml')
        self.file_path = self.get_parameter('file_path').value

        self.declare_parameter('encoder_topic', '/encoder/deg')
        self.encoder_topic = self.get_parameter('encoder_topic').value

        self.subscription = self.create_subscription(Float32, self.encoder_topic, self.encoder_callback, 1)

        latching_qos = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(Float32, '~/tendon_length', qos_profile=latching_qos)

        self.tendon_length = self.load_tendon_length()
        self.prev_stored_tendon_length = self.tendon_length
        self.prev_encoder_value = None  
        
        self.publish_tendon_length()


    def publish_tendon_length(self):
        msg_out = Float32()
        msg_out.data = self.tendon_length
        self.publisher.publish(msg_out)


    def encoder_callback(self, encoder_msg):

        encoder_value = encoder_msg.data

        if self.prev_encoder_value is not None:
            encoder_movement = self.calculate_movement(encoder_value, self.prev_encoder_value)
            
            ### TODO: Add more sophisticated tendon length model here
            
            drum_diameter=0.01
            drum_circumference=math.pi*drum_diameter
            
            delta_tendon = drum_circumference * encoder_movement/360.0

            self.tendon_length += delta_tendon

            ### 

            if abs(self.tendon_length - self.prev_stored_tendon_length) > self.write_to_file_threshold:
                self.publish_tendon_length()
                self.update_tendon_length_file()
                self.prev_stored_tendon_length = self.tendon_length

        self.prev_encoder_value = encoder_value


    def calculate_movement(self, current_value, previous_value):
        movement = current_value - previous_value

        # Handle the case of a jump from 360 to 0 (or vice versa)
        if movement > 180:
            movement -= 360
        elif movement < -180:
            movement += 360

        return movement


    def load_tendon_length(self):
        try:
            with open(self.file_path, 'r') as file:
                data = yaml.safe_load(file)
                if 'tendon_length' in data:
                    return data['tendon_length']
        except (FileNotFoundError, yaml.YAMLError):
            pass
        return 0.0  # Default value if file doesn't exist or is invalid


    def update_tendon_length_file(self):
        data = {'tendon_length': self.tendon_length}
        with open(self.file_path, 'w') as file:
            yaml.dump(data, file)



def main(args=None):
    rclpy.init(args=args)

    tendon_length_node = TendonLengthNode()

    rclpy.spin(tendon_length_node)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    tendon_length_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
