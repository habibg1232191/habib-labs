#!/usr/bin/env python3
"""Ручное управление черепашкой turtlesim из окна Tkinter."""

import math
import time
import tkinter as tk
from tkinter import ttk

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import Empty
from turtlesim.msg import Pose


class ManualController(Node):
    """Публикует команды скорости и вызывает сервисы turtlesim."""

    def __init__(self):
        super().__init__('manual_controller')
        self.velocity = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        self.create_subscription(Pose, '/turtle1/pose', self.on_pose, 1)
        self.service_clients = {
            name: self.create_client(Empty, name)
            for name in ('/clear', '/reset')
        }
        self.pending_request = None
        self.heading = None
        self.target = None
        self.direction = 0
        self.speed = 1.6
        self.deadline = 0.0

    def wait_for_simulator(self):
        """Ожидает позу, подписчика скорости и сервисы симулятора."""
        self.get_logger().info('Ожидание готовности TurtleSim…')
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline:
            if (
                self.heading is not None
                and self.velocity.get_subscription_count() > 0
                and all(client.service_is_ready() for client in self.service_clients.values())
            ):
                return
            rclpy.spin_once(self, timeout_sec=0.1)
        raise SystemExit('TurtleSim не готов: истекло время ожидания (30 с).')

    def on_pose(self, pose):
        """Сохраняет текущий угол черепашки."""
        self.heading = pose.theta

    def stop(self):
        """Отменяет манёвр и публикует нулевую скорость."""
        self.target = None
        self.direction = 0
        self.deadline = 0.0
        self.velocity.publish(Twist())

    def move(self, direction):
        """Запускает или продлевает линейное движение на 0,35 с."""
        if self.pending_request is None:
            self.target = None
            self.direction = direction
            self.deadline = time.monotonic() + 0.35

    def turn(self, direction, degrees=90):
        """Задаёт цель на заданный угол от текущего угла."""
        if self.pending_request is not None or self.target is not None:
            return
        if self.heading is None:
            self.get_logger().warn('Ожидание /turtle1/pose')
            return
        self.target = self.heading + direction * math.radians(degrees)
        self.direction = 0
        self.deadline = time.monotonic() + 3.0

    def update_velocity(self):
        """Публикует скорость до завершения текущего манёвра."""
        if not self.deadline:
            return
        if time.monotonic() >= self.deadline:
            self.stop()
            return

        message = Twist()
        message.linear.x = self.direction * self.speed
        if self.target is not None:
            error = math.remainder(self.target - self.heading, math.tau)
            if abs(error) <= 0.008:
                self.stop()
                return
            message.angular.z = max(-2.5, min(2.5, 5.0 * error))
        self.velocity.publish(message)

    def call_service(self, name, set_status):
        """Останавливает черепашку и отправляет запрос без ожидания в Tk."""
        self.stop()
        if self.pending_request is not None:
            return
        client = self.service_clients[name]
        if not client.service_is_ready():
            set_status(f'Сервис {name} недоступен. Запустите turtlesim.')
            return

        self.pending_request = client.call_async(Empty.Request())
        set_status(f'Ожидание ответа {name}…')
        self.pending_request.add_done_callback(
            lambda future: self.on_service_done(future, name, set_status))

    def on_service_done(self, future, name, set_status):
        """Разрешает движение после ответа симулятора."""
        self.pending_request = None
        if future.exception() is not None:
            set_status(f'Ошибка вызова {name}.')
        elif name == '/reset':
            self.heading = None
            set_status('Симулятор сброшен.')
        else:
            set_status('Рисунок очищен.')


class ControlWindow:
    """Связывает кнопки и клавиши с командами узла."""

    def __init__(self, root, node):
        self.root = root
        self.node = node
        self.root.title('Управление turtlesim')
        self.status = tk.StringVar(master=root, value='Готово к управлению.')
        self.speed_label = tk.StringVar(master=root, value='Скорость 1,6 ед./с')

        buttons = (
            ('Вперёд', lambda: node.move(1), 0, 1),
            ('Влево 90°', lambda: node.turn(1), 1, 0),
            ('Стоп', node.stop, 1, 1),
            ('Вправо 90°', lambda: node.turn(-1), 1, 2),
            ('Влево 45°', lambda: node.turn(1, 45), 2, 0),
            ('Вправо 45°', lambda: node.turn(-1, 45), 2, 2),
            ('Назад', lambda: node.move(-1), 2, 1),
            ('Очистить',
             lambda: node.call_service('/clear', self.status.set), 3, 0),
            ('Сброс',
             lambda: node.call_service('/reset', self.status.set), 3, 2),
        )
        for label, command, row, column in buttons:
            ttk.Button(root, text=label, command=command).grid(
                row=row, column=column, padx=6, pady=4, sticky='ew')

        ttk.Label(root, textvariable=self.speed_label).grid(
            row=4, columnspan=3, pady=(8, 0))
        slider = ttk.Scale(root, from_=0.2, to=3.0, orient='horizontal')
        slider.set(node.speed)
        slider.configure(command=self.set_speed)
        slider.grid(row=5, columnspan=3, padx=8, pady=4, sticky='ew')
        ttk.Label(
            root, text='W/S — ход · A/D — 90° · Z/X — 45° · Пробел — стоп · Q — выход',
        ).grid(
            row=6, columnspan=3, padx=8, pady=4)
        ttk.Label(root, textvariable=self.status).grid(
            row=7, columnspan=3, padx=8, pady=4)
        for column in range(3):
            root.columnconfigure(column, weight=1)

        self.keys = {
            'w': lambda: node.move(1),
            's': lambda: node.move(-1),
            'a': lambda: node.turn(1),
            'd': lambda: node.turn(-1),
            'z': lambda: node.turn(1, 45),
            'x': lambda: node.turn(-1, 45),
            'space': node.stop,
            'q': root.quit,
        }
        # Обрабатываем пробел до стандартного действия кнопки в фокусе.
        for widget in (root, *root.winfo_children()):
            widget.bind('<KeyPress>', self.on_key)
        root.protocol('WM_DELETE_WINDOW', root.quit)
        root.after(0, self.poll_ros)

    def set_speed(self, value):
        """Обновляет линейную скорость движения и подпись ползунка."""
        self.node.speed = round(float(value), 1)
        speed = f'{self.node.speed:.1f}'.replace('.', ',')
        self.speed_label.set(f'Скорость {speed} ед./с')

    def on_key(self, event):
        """Выполняет команду для клавиши в английской раскладке."""
        command = self.keys.get(event.keysym.lower())
        if command is not None:
            command()
            return 'break'
        return None

    def poll_ros(self):
        """Обслуживает ROS без блокировки графического цикла."""
        if not rclpy.ok():
            self.root.quit()
            return
        rclpy.spin_once(self.node, timeout_sec=0.0)
        self.node.update_velocity()
        self.root.after(20, self.poll_ros)


def main(args=None):
    """Запускает графический контроллер ROS 2."""
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = ManualController()
    root = None
    try:
        node.wait_for_simulator()
        try:
            root = tk.Tk()
        except tk.TclError as exc:
            raise SystemExit(f'Не удалось открыть окно Tkinter: {exc}') from exc
        ControlWindow(root, node)
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        if root is not None and rclpy.ok():
            node.stop()
        node.destroy_node()
        rclpy.try_shutdown()
        if root is not None:
            root.destroy()


if __name__ == '__main__':
    main()
