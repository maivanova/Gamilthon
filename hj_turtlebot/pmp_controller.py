#!/usr/bin/env python3
import math
from typing import List, Tuple

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class PMPController(Node):
    def __init__(self):
        super().__init__('pmp_controller')

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10
        )
        self.timer = self.create_timer(0.1, self.control_loop)

        # Цель
        self.goal_x = 2.0
        self.goal_y = 2.0
        self.goal_theta = 0.0

        # Состояние робота
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.have_odom = False
        self.reached_goal = False

        # Ограничения управления
        self.v_candidates: List[float] = [0.0, 0.08, 0.16, 0.22]
        self.w_candidates: List[float] = [-1.5, -1.0, -0.5, 0.0, 0.5, 1.0, 1.5]

        # Веса функционала
        self.q_pos = 4.0
        self.q_theta = 0.3
        self.r_v = 0.15
        self.r_w = 0.08

        # Шаг предсказания
        self.dt = 0.1

        self.get_logger().info('PMP controller started')
        self.get_logger().info(
            f'Goal: x={self.goal_x:.2f}, y={self.goal_y:.2f}, theta={self.goal_theta:.2f}'
        )

    def odom_callback(self, msg: Odometry):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.have_odom = True

    def stop_robot(self):
        msg = Twist()
        msg.linear.x = 0.0
        msg.angular.z = 0.0
        self.cmd_pub.publish(msg)

    def control_loop(self):
        if not self.have_odom:
            return

        if self.reached_goal:
            self.stop_robot()
            return

        dx = self.goal_x - self.x
        dy = self.goal_y - self.y
        distance = math.hypot(dx, dy)

        # Если близко к цели — останавливаемся
        if distance < 0.12:
            self.reached_goal = True
            self.get_logger().info('Goal reached')
            self.stop_robot()
            return

        # Сопряжённые переменные (численное приближение)
        # Берём их как производные terminal/running cost по состоянию.
        lambda_x = -2.0 * self.q_pos * dx
        lambda_y = -2.0 * self.q_pos * dy

        desired_heading = math.atan2(dy, dx)
        heading_error = normalize_angle(desired_heading - self.yaw)
        lambda_theta = -2.0 * self.q_theta * heading_error

        best_u: Tuple[float, float] = (0.0, 0.0)
        best_H = float('inf')

        # Перебор допустимых управлений и минимум гамильтониана
        for v in self.v_candidates:
            for w in self.w_candidates:
                # Динамика уницикла
                x_dot = v * math.cos(self.yaw)
                y_dot = v * math.sin(self.yaw)
                theta_dot = w

                # Гамильтониан:
                # H = L(x,u) + lambda^T f(x,u)
                # L = q_pos * dist^2 + q_theta * err^2 + r_v * v^2 + r_w * w^2
                running_cost = (
                    self.q_pos * (dx * dx + dy * dy)
                    + self.q_theta * (heading_error * heading_error)
                    + self.r_v * (v * v)
                    + self.r_w * (w * w)
                )

                H = (
                    running_cost
                    + lambda_x * x_dot
                    + lambda_y * y_dot
                    + lambda_theta * theta_dot
                )

                # Лёгкая "одношаговая" проверка: после шага не должно сильно ухудшаться
                x_next = self.x + self.dt * x_dot
                y_next = self.y + self.dt * y_dot
                next_dist = math.hypot(self.goal_x - x_next, self.goal_y - y_next)

                # Небольшой штраф, если следующий шаг не приближает к цели
                if next_dist > distance + 1e-6:
                    H += 5.0

                if H < best_H:
                    best_H = H
                    best_u = (v, w)

        v_opt, w_opt = best_u

        msg = Twist()
        msg.linear.x = v_opt
        msg.angular.z = w_opt
        self.cmd_pub.publish(msg)

        self.get_logger().info(
            f'x={self.x:.2f}, y={self.y:.2f}, yaw={self.yaw:.2f}, '
            f'dist={distance:.2f}, v={v_opt:.2f}, w={w_opt:.2f}, H={best_H:.2f}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = PMPController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
