import rclpy
from rclpy.node import Node
import numpy as np
from geometry_msgs.msg import Point
from sensor_msgs.msg import JointState

class KinematicControlNode(Node):
    def __init__(self):
        super().__init__('kinematic_control_node')

        # --- Parámetros del robot ---
        self.joint_names = ["Revolucion_1", "Revolucion_3", "Revolucion_4", "Revolucion_5", "Revolucion_6"]
        n = len(self.joint_names)
        self.q = np.zeros(n)
        self.qdot = np.zeros(n)

        # --- DH del robot (ajustar según tu URDF) ---
        self.dh_params = np.array([
            [0.0,   np.pi/2,  0.078,  0.0],
            [0.07,  0.0,      0.0,    0.0],
            [0.07,  0.0,      0.0,    0.0],
            [0.0,   np.pi/2,  0.0,    0.0],
            [0.0,  -np.pi/2,  0.0,    0.0],
        ])

        # --- Control gains ---
        self.Kx = np.diag([0.5, 0.5, 0.5])  # para velocidad cartesiana
        self.Kp = 2.0                       # ganancia proporcional articular
        self.dt = 0.02                      # paso de integración
        self.lambda_dls = 0.01              # amortiguamiento DLS

        # --- Variables ---
        self.x_des = np.zeros(3)
        self.q_ref = np.zeros(n)

        # --- Subs y pubs ---
        self.sub_joints = self.create_subscription(JointState, '/joint_states', self.joint_cb, 10)
        self.sub_target = self.create_subscription(Point, '/target_position', self.target_cb, 10)
        self.timer = self.create_timer(self.dt, self.control_loop)

        self.pub_cmd = self.create_publisher(JointState, '/joint_command', 10)

    # -----------------------------
    # CALLBACKS
    # -----------------------------
    def joint_cb(self, msg):
        for i, name in enumerate(self.joint_names):
            if name in msg.name:
                idx = msg.name.index(name)
                self.q[i] = msg.position[idx]

    def target_cb(self, msg):
        self.x_des = np.array([msg.x, msg.y, msg.z])

    # -----------------------------
    # CONTROL LOOP
    # -----------------------------
    def control_loop(self):
        # 1) Cinemática directa
        x_actual = self.forward_kinematics(self.q)

        # 2) Error cartesiano
        e = self.x_des - x_actual

        # 3) Velocidad deseada del efector
        xdot_des = self.Kx @ e

        # 4) Jacobiano
        J = self.jacobian(self.q)

        # 5) Pseudoinversa DLS
        J_dls = J.T @ np.linalg.inv(J @ J.T + (self.lambda_dls ** 2) * np.eye(3))

        # 6) Velocidades articulares deseadas
        qdot_ref = J_dls @ xdot_des

        # 7) Integración a posición de referencia
        self.q_ref += qdot_ref * self.dt

        # 8) Control PD en espacio articular
        q_error = self.q_ref - self.q
        qdot_cmd = self.Kp * q_error  # simple P controller

        # 9) Publicar comando
        msg = JointState()
        msg.name = self.joint_names
        msg.position = list(self.q + qdot_cmd * self.dt)
        self.pub_cmd.publish(msg)

    # -----------------------------
    # FUNCIONES DE CINEMÁTICA
    # -----------------------------
    def Tdh(self, a, alpha, d, theta):
        ca, sa = np.cos(alpha), np.sin(alpha)
        ct, st = np.cos(theta), np.sin(theta)
        return np.array([
            [ct, -st*ca,  st*sa, a*ct],
            [st,  ct*ca, -ct*sa, a*st],
            [0,   sa,     ca,    d],
            [0,   0,      0,     1]
        ])

    def forward_kinematics(self, q):
        T = np.eye(4)
        for i in range(len(q)):
            a, alpha, d, theta_offset = self.dh_params[i]
            T = T @ self.Tdh(a, alpha, d, q[i] + theta_offset)
        return T[:3, 3]

    def jacobian(self, q):
        """ Jacobiano geométrico (solo posición) """
        n = len(q)
        T = np.eye(4)
        J = np.zeros((3, n))
        origins = [np.zeros(3)]
        z_axes = [np.array([0, 0, 1])]

        for i in range(n):
            a, alpha, d, theta_offset = self.dh_params[i]
            T = T @ self.Tdh(a, alpha, d, q[i] + theta_offset)
            origins.append(T[:3, 3])
            z_axes.append(T[:3, 2])

        o_n = origins[-1]
        for i in range(n):
            J[:, i] = np.cross(z_axes[i], (o_n - origins[i]))

        return J[:3, :]

# -----------------------------
def main(args=None):
    rclpy.init(args=args)
    node = KinematicControlNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
