# Материалы к лабораторной работе

Тема: `Разработка ROS 2 узла обработки телеметрических данных БПЛА`

Материалы подготовлены на основе реального проекта `gazebo_harmonic_ardupilot` и используют его существующую инфраструктуру:

- Gazebo Harmonic world `random_terrain_ardupilot`
- ArduPilot SITL
- `ros_gz_bridge`
- узел `pose_adapter`
- узел `mission_controller`
- topic `/terrain_mapping/vehicle/pose`
- topic `/terrain_mapping/mission/state`

## Состав папки

- `uav_telemetry_lab/` — готовый ROS 2 package с частично реализованным узлом `telemetry_processor`
- `teacher_reference/` — эталонный файл с корректной реализацией узла для проверки

## Что должен сделать студент

В файле `uav_telemetry_lab/uav_telemetry_lab/nodes/telemetry_processor.py` необходимо закончить:

- извлечение телеметрических полей из `PoseStamped`
- вычисление компонент скорости по последовательным сообщениям `PoseStamped`
- вычисление модуля скорости
- заполнение итогового сообщения `nav_msgs/Odometry`
- проверку нижней и верхней границы высоты
- проверку ограничения по скорости
- публикацию предупреждений в topic `/lab/telemetry/warning`
- формирование и публикацию сводного статуса в `/lab/telemetry/status`

## Как встроить пакет в существующий workspace проекта

```bash
cd /home/amitryd/diplom
cp -r labs/lab_ros2_telemetry_student_files/uav_telemetry_lab \
  gazebo_harmonic_ardupilot/ros2_ws/src/
```

## Сборка

```bash
cd /home/amitryd/diplom/gazebo_harmonic_ardupilot/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select terrain_mapping_system uav_telemetry_lab
source install/setup.bash
```

## Запуск стенда

Терминал 1:

```bash
cd /home/amitryd/diplom/gazebo_harmonic_ardupilot
./run_with_ardupilot.sh
```

Терминал 2:

```bash
cd /home/amitryd/diplom/gazebo_harmonic_ardupilot
./run_ardupilot_sitl.sh
```

Терминал 3:

```bash
cd /home/amitryd/diplom/gazebo_harmonic_ardupilot/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch uav_telemetry_lab telemetry_processing.launch.py
```

## Полезные команды проверки

```bash
ros2 topic list | grep terrain_mapping
ros2 topic echo /terrain_mapping/vehicle/pose --once
ros2 topic echo /terrain_mapping/mission/state --once
ros2 topic echo /lab/telemetry/processed --once
ros2 topic echo /lab/telemetry/warning
ros2 topic echo /lab/telemetry/status
```

## Ожидаемое поведение

- `mission_controller` формирует полетное задание и перемещает БПЛА через MAVLink
- `sim_bridge.launch.py` поднимает `ros_gz_bridge` и `pose_adapter`
- узел `telemetry_processor` получает нормализованную позу БПЛА из `/terrain_mapping/vehicle/pose`
- узел `telemetry_processor` получает состояние миссии из `/terrain_mapping/mission/state`
- после доработки TODO-блоков узел публикует:
  - обработанную телеметрию `nav_msgs/Odometry` в `/lab/telemetry/processed`
  - предупреждения `std_msgs/String` в `/lab/telemetry/warning`
  - сводный статус `std_msgs/String` в `/lab/telemetry/status`

## Что именно реализует студент

Самостоятельная часть теперь разбита на несколько методов, а не на один короткий фрагмент:

- `_extract_pose_sample(...)`
- `_compute_velocity(...)`
- `_fill_odometry(...)`
- `_build_warning_text(...)`
- `_build_status_text(...)`

За счет этого студенту приходится писать заметно больше кода, но структура node, launch и интеграция с проектом уже подготовлены.

## Эталонный файл для преподавателя

Для проверки добавлен файл:

```text
teacher_reference/telemetry_processor_solution.py
```

Он содержит полностью реализованный вариант того же узла. Его удобно использовать как образец при проверке студенческого решения или для быстрого сравнения с файлом:

```text
uav_telemetry_lab/uav_telemetry_lab/nodes/telemetry_processor.py
```
