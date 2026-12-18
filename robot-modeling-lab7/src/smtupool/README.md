# Запуск
Пакет зависит от Plankton https://sdb.smtu.ru/gitlab/rmk/plankton и без него работать не будет

Setup source:
```bash
source /opt/ros/iron/setup.bash
source $HOME/ros2_ws/install/setup.bash
source /usr/share/gazebo/setup.sh
```
Run empty:
```bash
ros2 launch smtupool empty_pool.launch 
```
Run with objects:
```bash
ros2 launch smtupool pool_with_objects.launch 
```

Run pool 4m with buoys:
```bash
ros2 launch smtupool pool_4m_with_buoys.launch
```