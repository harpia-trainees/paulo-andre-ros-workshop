"""Aula 3 — route_mapper.

Faz o robô percorrer uma lista de pontos (waypoints) usando a odometria, para o
Cartographer mapear a sala sozinho. Complete os TODO 1 a 8 (o 9 é extensão).
Rode com: ros2 run robo_py route_mapper --ros-args -p use_sim_time:=true
"""
import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


class RouteMapper(Node):

    def __init__(self):
        super().__init__('route_mapper')

        self.waypoints = self.declare_parameter('waypoints', [6.0, 0.0, 6.0, 6.0, 0.0, 6.0, 0.0, 0.0]).value
        self.v_max = self.declare_parameter('v_max', 0.3).value
        self.w_max = self.declare_parameter('w_max', 0.5).value
        self.tol = self.declare_parameter('tolerance', 0.10).value
        self.k_lin = self.declare_parameter('k_lin', 0.5).value
        self.k_ang = self.declare_parameter('k_ang', 1.5).value

        self.route = [(self.waypoints[i], self.waypoints[i + 1]) for i in range(0, len(self.waypoints), 2)]

        self.idx = 0              # índice do ponto atual
        self.x = self.y = self.yaw = 0.0
        self.have_odom = False
        self.done = False

        self.create_subscription(Odometry, '/odom', self.on_odom, 10)

        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.create_timer(0.1, self.step)

    def on_odom(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.yaw = math.atan2(2 * (msg.pose.pose.orientation.w * msg.pose.pose.orientation.z + msg.pose.pose.orientation.x * msg.pose.pose.orientation.y),
                              1 - 2 * (msg.pose.pose.orientation.y * msg.pose.pose.orientation.y + msg.pose.pose.orientation.z * msg.pose.pose.orientation.z))
        self.have_odom = True

    def on_scan(self, msg):
        for range in msg.ranges:
            if range < 0.3:
                self.get_logger().info('Obstáculo detectado a menos de 0,3 m')
                self.idx = len(self.route)  # Parar o robô
                break

    def step(self):
        cmd = Twist()  # começa zerado = robô parado

        if not self.have_odom:
            # Ainda sem odometria: fica parado, mas o percurso não começou
            self.cmd_pub.publish(cmd)
            return

        if self.idx >= len(self.route):
            if not self.done:
                self.get_logger().info('Percurso concluído: salve o mapa agora')
                self.done = True
            self.cmd_pub.publish(cmd)
            return

        target_x, target_y = self.route[self.idx]
        dist = math.hypot(target_x - self.x, target_y - self.y)
        angle_to_target = math.atan2(target_y - self.y, target_x - self.x)
        erro = math.atan2(math.sin(angle_to_target - self.yaw), math.cos(angle_to_target - self.yaw))

        if dist < self.tol:
            self.get_logger().info(f'Ponto {self.idx} atingido: ({target_x:.2f}, {target_y:.2f})')
            self.idx += 1
        elif abs(erro) > 0.2:
            cmd.angular.z = max(-self.w_max, min(self.w_max, self.k_ang * erro))
        else:
            cmd.linear.x = min(self.v_max, self.k_lin * dist)
            cmd.angular.z = max(-self.w_max, min(self.w_max, self.k_ang * erro))

        if self.cmd_pub is not None:
            self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = RouteMapper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
