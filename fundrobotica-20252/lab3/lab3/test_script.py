import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import random
import math
from builtin_interfaces.msg import Time

class RandomJointStatePublisher(Node):
    def __init__(self):
        super().__init__('random_joint_state_publisher')
        self.publisher_ = self.create_publisher(JointState, '/joint_states', 10)
        self.timer = self.create_timer(1.0, self.timer_callback)  # cada segundo
        self.joint_names = [
            "Revolucion_1",
            "Revolucion_2",
            "Revolucion_3",
            "Revolucion_4",
            "Revolucion_5",
            "Revolucion_6",
            "Revolucion_7"
        ]
        self.get_logger().info("Random JointState Publisher iniciado...")

    def timer_callback(self):
        msg = JointState()
        # Tiempo del sistema
        now = self.get_clock().now().to_msg()
        msg.header.stamp = now

        # Nombres de las articulaciones
        msg.name = self.joint_names

        # Posiciones aleatorias entre -pi y pi
        msg.position = [random.uniform(-math.pi, math.pi) for _ in self.joint_names]

        # Velocidad y esfuerzo vacíos
        msg.velocity = []
        msg.effort = []

        self.publisher_.publish(msg)
        self.get_logger().info(f"Publicado: {msg.position}")


def main(args=None):
    rclpy.init(args=args)
    node = RandomJointStatePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

