# Моделирование роботов · Вариант №9

**Гиличов Х.Ш.**

| Работа | Задание | Отчёт |
| --- | --- | --- |
| [№5](robot-modeling-lab5/) | Ручное построение буквы «К» | [PDF](robot-modeling-lab5/report/Lab5_Variant9.pdf) |
| [№6](robot-modeling-lab6/) | Автономное построение дома | [PDF](robot-modeling-lab6/report/Lab6_Variant9.pdf) |
| [№7](robot-modeling-lab7/) | Управление катамараном Waterstrider | [PDF](robot-modeling-lab7/report/Lab7_Variant9.pdf) |
| [№8](robot-modeling-lab8/) | Правильный шестиугольник с PID-регулятором | [PDF](robot-modeling-lab8/report/Lab8_Variant9.pdf) |

## Запуск в Ubuntu с ROS 2

Откройте терминал в папке с этим README и выполните команду нужной работы.

| Команда | Лабораторная работа |
| --- | --- |
| `bash run.sh 5` | Буква «К» вручную |
| `bash run.sh 6` | Контур дома |
| `bash run.sh 7` | Управление катамараном |
| `bash run.sh 8` | Правильный шестиугольник со стороной 2 м |

Скрипт использует локальную ROS 2 и запускает приложения напрямую. При первом запуске он собирает нужные пакеты через colcon в `.ros2_ws/`. Для №8 автоматически собираются и пакеты №7. Сборка плагинов Gazebo может занять несколько минут. Повторный запуск использует готовую сборку, пока исходники не изменились.

Целевая среда — Ubuntu 22.04 с ROS 2 Humble. Скрипт использует активную версию ROS 2 либо подключает Humble, если она доступна. Требуются установленные зависимости проекта.

- №5 и №6 — turtlesim, для №5 также Tkinter.
- №7 и №8 — Gazebo Classic 11 с заголовками для сборки, gazebo_ros, gazebo_plugins, Xacro, robot_state_publisher, Eigen и Protobuf. В №7 для управления используется turtle_teleop_key из turtlesim.
- №8 — также RViz2.

Запускайте работы по очереди. Для завершения нажмите **Ctrl+C** в терминале запуска.

В №5 используйте W/S для движения и A/D, Z/X для поворотов на 90° и 45°. В №7 управляйте стрелками в терминале. №6 и №8 выполняются автоматически.

[Снимок RViz](robot-modeling-lab8/rviz.png) · [Результаты заезда](robot-modeling-lab8/results/)

За основу взяты [проекты лабораторных работ №5–8](https://github.com/habibg1232191/layla-labs) и [материалы по Gazebo](https://github.com/ASTU-MR/Lesson-4-GazeboBase).
