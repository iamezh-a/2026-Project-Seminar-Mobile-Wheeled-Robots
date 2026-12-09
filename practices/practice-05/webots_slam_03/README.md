# Практическая работа 5 — SLAM, вариант 03

Ежов Иван Максимович. TurtleBot3 Burger, ROS 2 Jazzy, Webots R2025a.

## Сборка

В Ubuntu репозиторий курса находится в `~/2026-Project-Seminar-Mobile-Wheeled-Robots`, исходники практик смонтированы в Docker как `~/practices_ws/src`. Webots и local_simulation_server.py работают на Mac. Сервер должен быть запущен до эксперимента.

В контейнере выполнить

```bash
cd ~/practices_ws
colcon build --packages-select webots_slam_03 --symlink-install
source install/local_setup.zsh
```

Зависимости ROS — webots_ros2_driver, webots_ros2_control, webots_ros2_turtlebot, controller_manager, diff_drive_controller, joint_state_broadcaster, robot_state_publisher, tf2_ros, slam_toolbox, nav2_map_server, nav2_lifecycle_manager, rosbag2, rosbag2_py, rclpy, numpy, tf_transformations. Для анализа нужны numpy, scipy, matplotlib, pandas, Pillow, PyYAML, nbformat, nbclient, ipykernel. В Ubuntu 24.04 они доступны через apt как python3-numpy, python3-scipy, python3-matplotlib, python3-pandas, python3-pil, python3-yaml, python3-nbformat, python3-nbclient, python3-ipykernel.

## Эксперименты

Каждый эксперимент запускается одним launch-файлом. Пример для первого эксперимента внутри Docker

```bash
ros2 launch webots_slam_03 spawn_robot.launch.py experiment:=1 mode:=realtime bag_dir:=$HOME/practices_ws/src/practice-05/webots_slam_03/bags/exp1
```

Аргумент experiment принимает 1, 2, 3 или 4. Соответствующие миры digits_exp1…digits_exp4 содержат encoderNoise 0, 0.02, 0.1 и 0. Локальный TurtleBot3Burger.proto связывает поле с PositionSensor обоих колёс. Все миры имеют одинаковую геометрию, старт (2.5, 0, π/2) и команды v=0.2 м/с, ω=0.08 рад/с. Робот движется без обратной связи по GT. GT используется для определения четырёх полных оборотов вокруг центра площадки и завершения опыта.

Запись включена по умолчанию. Движение начинается после получения одометрии, карты и обнаружения подписок рекордера. После четвёртого оборота отправляется нулевая скорость, запись продолжается ещё 7 секунд симуляции для получения последней карты. Затем launch завершает все процессы. Выход каждого драйвера через managed_controller.py останавливает его дочерние процессы. Первое robot_description содержит ros2_control, что устраняет случайный отказ загрузки интерфейсов колёс.

Существующий каталог bag не перезаписывается. Для повторных экспериментов задавайте новый bag_dir и сохраните первоначальные данные отдельно. `drive:=false` позволяет проверить запись со стоящим роботом. `use_rviz:=false` отключает окно визуализации. `mode:=fast` ускоряет Webots и может приводить к пропуску сканов. Сохранённые опыты 1–3 выполнены в Fast при одинаковых условиях; опыт 4 записан в Real-time для устойчивой обработки сканов. Логи каждого запуска находятся рядом с bag.

Для всех четырёх запусков подряд

```bash
bash ~/practices_ws/src/practice-05/webots_slam_03/run_all.sh
```

## Конфигурация

Стандартная конфигурация взята из example_webots_slam курса. Для совместимости разрешение изменено с 0.05 на 0.01 м, чтобы совпадать с эталоном. Используются odom, map, base_footprint и /scan, время симуляции и mapping через online_async_launch.py. Исходная конфигурация сохранена в config/slam_toolbox_params.yaml. Конфигурация колёс и интерфейсы робота локальные, взяты из установленного пакета webots_ros2_turtlebot. Сохранён коэффициент wheel_separation_multiplier=1.1 из примера курса во всех четырёх опытах.

В `tuned.yaml` сопоставление сканов включено (`use_scan_matching=true`), а замыкание петель отключено (`do_loop_closing=false`). По сравнению со стандартной конфигурацией `minimum_time_interval` уменьшен с 0.5 до 0.2 с, `minimum_travel_distance` — с 0.5 до 0.2 м, `minimum_travel_heading` — с 0.5 до 0.15 рад; `link_match_minimum_response_fine` повышен с 0.1 до 0.2. Это позволяет чаще сопоставлять сканы и строже принимать совпадения без поправок от замыкания петель в сцене с повторяющимися элементами.

Предварительно проверялся набор `minimum_travel_distance=0.1`, `minimum_travel_heading=0.1`, `minimum_time_interval=0.2`, `scan_buffer_size=30`, `loop_match_minimum_chain_size=5`: ATE 5.289 м, IoU 0.00365. Для четвёртого опыта выбран более умеренный набор параметров. Предварительная запись находится в `bags/tuning_dense_scans` и не входит в итоговые таблицы.

## Данные и анализ

В `bags/exp1`…`bags/exp4` записаны /clock, /tf, /tf_static, /odom и /map. TF содержит истинную world → base_link_gt и коррекцию SLAM map → odom. /odom содержит чистую колёсную одометрию. /map содержит последовательность построенных сеток. Эталон maps/digits.pgm и digits.yaml публикуется отдельно как /reference_map и служит только оценке. Истинная поза не подаётся в SLAM или одометрию.

analysis/slam_analysis.ipynb содержит выполненный код, графики, таблицы и выводы. analysis/analyze.py содержит тот же расчёт для пакетного выполнения. Графики errors_exp*.png, maps_comparison.png и таблицы trajectory_metrics.csv, loop_closure.csv, map_metrics.csv сохранены отдельно. Пороги ячеек и правила совмещения подробно приведены в ноутбуке. Сравнение использует фиксированный стартовый поворот и перенос, без подгонки по траектории, позы интерполируются по общему времени симуляции. Чистая одометрия преобразуется постоянным world → odom, оценка SLAM использует map → odom.

Повторное выполнение ноутбука внутри Docker

```bash
source /opt/ros/jazzy/setup.bash
cd ~/practices_ws/src/practice-05/webots_slam_03/analysis
python3 execute_notebook.py
```

Для просмотра откройте ipynb в Jupyter или VS Code. Сохранённые выводы доступны без повторного запуска симуляции.

Основа реализации — примеры курса PathPlanning/2026-Project-Seminar-Mobile-Wheeled-Robots, лицензия исходников Apache-2.0. Сцена и эталон перенесены из собственной практики 4. Работа подготовлена локально в ветке practice-05.
