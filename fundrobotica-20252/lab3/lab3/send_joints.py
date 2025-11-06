#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import random
import math
import time

class RandomJointPublisher(Node):

    def __init__(self):
        super().__init__('random_joint_publisher')

        # === CONFIGURA TUS JOINTS AQUÍ ===
        self.joint_names = [
            'joint1',   # Cambia por los nombres reales de tu URDF
            'joint2',
            'joint3',
            'joint4',
            'joint5',
            'joint6'
            # Agrega o quita según tu robot
        ]

        # Límites seguros (ajusta según tu robot)
        self.joint_limits = [
            (-3.14, 3.14),   # joint1: -180° a 180°
            (-1.57, 1.57),   # joint2: -90° a 90°
            (-2.0, 2.0),
            (-3.14, 3.14),
            (-1.57, 1.57),
            (-3.14, 3.14)
        ]

        # Estado actual
        self.current = [0.0] * len(self.joint_names)
        self.target = [0.0] * len(self.joint_names)

        # Publicador
        self.publisher = self.create_publisher(JointState, '/joint_states', 10)

        # Timer: cambia posición cada 5 segundos
        self.create_timer(5.0, self.new_random_pose)

        # Timer de interpolación: 30 Hz
        self.create_timer(1/30.0, self.publish_interpolated)

        self.get_logger().info('Random Joint Publisher iniciado. Cambiando pose cada 5 segundos...')

    def new_random_pose(self):
        """Genera una nueva posición aleatoria objetivo"""
        self.target = [
            random.uniform(low, high)
            for low, high in self.joint_limits
        ]
        self.get_logger().info(f'Nueva pose objetivo: {[round(p, 2) for p in self.target]}')

    def publish_interpolated(self):
        """Publica estado interpolado suavemente"""
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names

        # Interpolación lineal
        moved = False
        step_size = 0.05  # velocidad de movimiento (ajustable)

        for i in range(len(self.current)):
            diff = self.target[i] - self.current[i]
            if abs(diff) > 0.01:
                step = step_size if diff > 0 else -step_size
                self.current[i] += min(abs(step), abs(diff)) * (1 if diff > 0 else -1)
                moved = True
            else:
                self.current[i] = self.target[i]

        msg.position = self.current
        self.publisher.publish(msg)

        # Opcional: log cuando llega
        if not moved:
            self.get_logger().info('Pose alcanzada.', once=True)


def main(args=None):
    rclpy.init(args=args)
    node = RandomJointPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Nodo detenido por el usuario.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()