#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Point
import numpy as np

class IKPositionController(Node):

    def __init__(self):
        super().__init__('ik_position_controller')

        # === JOINTS (exactamente los del URDF) ===
        self.joint_names = [
            "Revolucion_1", "Revolucion_3", "Revolucion_4",
            "Revolucion_5", "Revolucion_6", "Revolucion_7"
        ]

        # === ESTADO INICIAL (home seguro) ===
        self.current_q = np.zeros(6)
        self.target_q = np.zeros(6)
        self.ref_q = np.zeros(6)

        # === PARÁMETROS DH CALIBRADOS (del URDF) ===
        self.dh_params = np.array([
            [0.0,   np.pi/2,  0.078,  0.0],  # Revolucion_1
            [0.07,  0.0,      0.0,    0.0],  # Revolucion_3
            [0.07,  0.0,      0.0,    0.0],  # Revolucion_4
            [0.0,   np.pi/2,  0.0,    0.0],  # Revolucion_5
            [0.0,  -np.pi/2,  0.0,    0.0],  # Revolucion_6
            [0.0,   0.0,      0.0,    0.0]   # Revolucion_26
        ])

        # === LÍMITES ARTICULARES (según URDF) ===
        self.q_limits = np.array([
            [0.0,      np.pi],     # Rev1 (solo positivo)
            [-np.pi,   np.pi],     # Rev3
            [-np.pi,   np.pi],     # Rev4
            [-np.pi,   np.pi],     # Rev5
            [-np.pi,   np.pi],     # Rev6
            [-np.pi,   np.pi]      # Rev7
        ])

        # === PUBLICADOR ===
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)

        # === SUSCRIPTOR: recibe [x, y, z] ===
        self.create_subscription(Point, '/target_position', self.position_callback, 10)

        # === CONTROL SUAVE (30 Hz) ===
        self.create_timer(0.03, self.control_loop)

        # === LOG INICIAL ===
        p_home = self.forward_position(np.zeros(6))
        self.get_logger().info(f"IK listo. Posición en home: [{p_home[0]:.3f}, {p_home[1]:.3f}, {p_home[2]:.3f}]")
        self.get_logger().info("Envía Point a /target_position → {x: 0.1, y: 0.0, z: 0.15}")

    # ===================================================================
    # 1. Cinemática Directa (posición del efector)
    # ===================================================================
    def forward_position(self, q):
        T = np.eye(4)
        for i in range(6):
            a, alpha, d, theta_off = self.dh_params[i]
            theta = q[i] + theta_off
            ct, st = np.cos(theta), np.sin(theta)
            ca, sa = np.cos(alpha), np.sin(alpha)
            T_i = np.array([
                [ct, -st*ca,  st*sa, a*ct],
                [st,  ct*ca, -ct*sa, a*st],
                [0,   sa,     ca,    d],
                [0,   0,      0,     1]
            ])
            T = T @ T_i
        return T[:3, 3]

    # ===================================================================
    # 2. Jacobiano de posición (3x6) - numérico robusto
    # ===================================================================
    def position_jacobian(self, q):
        Jp = np.zeros((3, 6))
        p_e = self.forward_position(q)
        h = 1e-6
        for i in range(6):
            q_pert = q.copy()
            q_pert[i] += h
            p_pert = self.forward_position(q_pert)
            Jp[:, i] = (p_pert - p_e) / h
        return Jp

    # ===================================================================
    # 3. IK por posición (Damped Least Squares - CORREGIDO)
    # ===================================================================
    def inverse_kinematics_position(self, xyz_des, q0, max_iter=100, tol=1e-3):
        q = q0.copy()
        lambda_damp = 0.1
        step = 0.5

        for it in range(max_iter):
            p_current = self.forward_position(q)
            error = xyz_des - p_current
            error_norm = np.linalg.norm(error)

            if error_norm < tol:
                self.get_logger().info(f"IK convergió en {it} iter. Error: {error_norm:.5f}")
                break

            Jp = self.position_jacobian(q)
            JtJ = Jp.T @ Jp
            I = np.eye(6)

            try:
                J_pinv = np.linalg.inv(JtJ + lambda_damp**2 * I) @ Jp.T
            except np.linalg.LinAlgError:
                self.get_logger().warn("Singularidad detectada. Usando pseudoinversa.")
                J_pinv = np.linalg.pinv(Jp, rcond=1e-2)

            dq = J_pinv @ error
            q += step * dq
            q = np.clip(q, self.q_limits[:, 0], self.q_limits[:, 1])

        if error_norm > 0.05:
            self.get_logger().warn(f"No alcanzable. Error final: {error_norm:.4f}")

        return q

    # ===================================================================
    # 4. Recibir Xdes
    # ===================================================================
    def position_callback(self, msg):
        xyz_des = np.array([msg.x, msg.y, msg.z])
        self.get_logger().info(f"Xdes: [{msg.x:.3f}, {msg.y:.3f}, {msg.z:.3f}]")

        qdes = self.inverse_kinematics_position(xyz_des, self.current_q)
        self.target_q = qdes

        self.get_logger().info(f"qdes: {[round(q, 3) for q in qdes]}")

    # ===================================================================
    # 5. Control PD simulado (trayectoria suave)
    # ===================================================================
    def control_loop(self):
        alpha = 0.15
        self.ref_q = (1 - alpha) * self.ref_q + alpha * self.target_q

        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = self.joint_names
        js.position = self.ref_q.tolist()
        self.joint_pub.publish(js)

        self.current_q = self.ref_q.copy()


def main(args=None):
    rclpy.init(args=args)
    node = IKPositionController()
    rclpy.spin(node)


if __name__ == '__main__':
    main()