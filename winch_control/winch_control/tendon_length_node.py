import rclpy
from rclpy.node import Node

from std_msgs.msg import Float32

import yaml

class TendonLengthNode(Node):

    def __init__(self):
        super().__init__('tendon_length_node')
        
        self.file_path = "/colcon_ws/src/winch_control/launch/tendon_length.yaml"
        
        self.subscription = self.create_subscription(Float32, '/encoder/at_0x42/deg', self.encoder_callback, 10)
        self.publisher = self.create_publisher(Float32, '/tendon_length', 10)

        self.tendon_length = self.load_tendon_length()
        self.prev_encoder_value = None  
        

    def encoder_callback(self, encoder_msg):

        encoder_value = encoder_msg.data


        if self.prev_encoder_value is not None:
            encoder_movement = self.calculate_movement(encoder_value, self.prev_encoder_value)
            
            ### TODO: Add more sophisticated tendon length model here
            
            tendon_multiplier = 0.01
            self.tendon_length += tendon_multiplier * encoder_movement

            ### 

            msg_out = Float32()
            msg_out.data = self.tendon_length
            self.publisher.publish(msg_out)

            self.update_tendon_length_file()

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
