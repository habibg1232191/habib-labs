#!/usr/bin/env python3
"""Автономное построение контура дома в turtlesim."""

import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import Empty
from turtlesim.msg import Pose

from turtle_auto_control.instance_lock import AlreadyRunning, acquire_instance_lock

# Длина отрезка и абсолютный курс после его прохождения.
ROOF = math.hypot(2.0, 2.0)
HOUSE = ((4.0, 90), (3.0, 135), (ROOF, 225), (ROOF, 270), (3.0, 360))
DISTANCE_TOLERANCE = 0.002
ANGLE_TOLERANCE = 0.0005


def distance(first, second):
    """Вычисляет расстояние между двумя позами на плоскости."""
    return math.hypot(second.x - first.x, second.y - first.y)


class AutoController(Node):
    """Управляет движением с обратной связью по позе."""

    def __init__(self):
        super().__init__('auto_controller')
        self.velocity_publisher = self.create_publisher(
            Twist, '/turtle1/cmd_vel', 1)
        self.reset_client = self.create_client(Empty, '/reset')
        self.pose = None

    def on_pose(self, pose):
        """Сохраняет последние координаты, курс и скорости."""
        self.pose = pose

    def wait_for_pose(self, deadline):
        """Ожидает следующее сообщение Pose до заданного срока."""
        previous_pose = self.pose
        while self.pose is previous_pose:
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                raise RuntimeError('Истекло время ожидания позы.')
            rclpy.spin_once(self, timeout_sec=remaining)
        return self.pose

    def initialize_turtle(self):
        """Возвращает черепашку в центр чистого поля с курсом 0."""
        if not self.reset_client.wait_for_service(timeout_sec=30.0):
            raise RuntimeError('Сервис /reset недоступен.')
        request = self.reset_client.call_async(Empty.Request())
        rclpy.spin_until_future_complete(self, request, timeout_sec=5.0)
        if not request.done() or request.result() is None:
            raise RuntimeError('Симулятор не ответил на /reset.')

        # Подписка создаётся после сброса, чтобы принять новую позу.
        self.create_subscription(Pose, '/turtle1/pose', self.on_pose, 1)
        deadline = time.monotonic() + 5.0
        self.wait_for_pose(deadline)
        while self.velocity_publisher.get_subscription_count() == 0:
            self.wait_for_pose(deadline)

    def publish_velocity(self, linear=0.0, angular=0.0):
        """Публикует продольную и угловую скорости."""
        command = Twist()
        command.linear.x = linear
        command.angular.z = angular
        self.velocity_publisher.publish(command)

    def stop(self):
        """Возвращает позу, в которой обе скорости стали нулевыми."""
        deadline = time.monotonic() + 1.0
        while True:
            self.publish_velocity()
            pose = self.wait_for_pose(deadline)
            if pose.linear_velocity == 0.0 and pose.angular_velocity == 0.0:
                return pose

    def advance_side(self, target):
        """Проходит одну сторону и измеряет её длину после остановки."""
        start = self.pose
        deadline = time.monotonic() + 8.0
        remaining = target - distance(start, self.pose)
        while remaining > DISTANCE_TOLERANCE:
            self.publish_velocity(linear=min(1.6, 4.0 * remaining))
            self.wait_for_pose(min(deadline, time.monotonic() + 1.0))
            remaining = target - distance(start, self.pose)
        length = distance(start, self.stop())
        if abs(length - target) > DISTANCE_TOLERANCE:
            raise RuntimeError(f'Длина вне допуска: {length:.5f} ед.')
        return length

    def turn_left(self, heading):
        """Поворачивает влево к заданному курсу и измеряет угол."""
        start = self.pose
        deadline = time.monotonic() + 5.0
        error = math.remainder(heading - self.pose.theta, math.tau)
        while error > ANGLE_TOLERANCE:
            self.publish_velocity(angular=min(2.4, 5.0 * error))
            self.wait_for_pose(min(deadline, time.monotonic() + 1.0))
            error = math.remainder(heading - self.pose.theta, math.tau)
        end = self.stop()
        final_error = math.remainder(heading - end.theta, math.tau)
        if abs(final_error) > ANGLE_TOLERANCE:
            raise RuntimeError('Курс после поворота вне допуска.')
        return math.remainder(end.theta - start.theta, math.tau)

    def draw_house(self):
        """Строит контур дома и измеряет невязку замыкания."""
        self.initialize_turtle()
        start = self.pose
        self.get_logger().info(
            f'Начало: x={start.x:.5f}, y={start.y:.5f}, '
            f'курс={math.degrees(start.theta):.4f}°')
        for side, (target, course) in enumerate(HOUSE, start=1):
            length = self.advance_side(target)
            # Абсолютный курс ограничивает накопление ошибок поворота.
            angle = self.turn_left(start.theta + math.radians(course))
            self.get_logger().info(
                f'Сторона {side}: {length:.5f} ед., '
                f'левый поворот: {math.degrees(angle):.4f}° '
                f'({angle:.6f} рад)')
        self.get_logger().info(
            f'Конец: x={self.pose.x:.5f}, y={self.pose.y:.5f}, '
            f'курс={math.degrees(self.pose.theta):.4f}°')
        self.get_logger().info(
            f'Невязка замыкания: {distance(start, self.pose):.5f} ед.')


def main(args=None):
    """Запускает один цикл построения фигуры."""
    try:
        lock = acquire_instance_lock('auto_controller')
    except AlreadyRunning as error:
        print(error, file=sys.stderr)
        return 1
    with lock:
        return run_controller(args)


def run_controller(args):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = AutoController()
    try:
        node.draw_house()
    except RuntimeError as error:
        node.get_logger().error(str(error))
        return 1
    except KeyboardInterrupt:
        return 130
    finally:
        node.publish_velocity()
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
