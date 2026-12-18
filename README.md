# Система автономного керування БПЛА в лабіринті Програмно-апаратне забезпечення систем рухомих об'єктів (група ІР-34, варіант 29)

ROS 2 пакет uav_nav керує квадрокоптером ArduPilot у симуляторі Gazebo. Він будує карту лабіринту за допомогою SLAM, планує маршрут через контрольні точки алгоритмом Weighted A\* і облітає статичні та динамічні перешкоди.

Параметри варіанту:
Маршрут R01: (4.6, 0.8) -> (6.4, 1.4) -> (8.2, 0.5) -> (6.4, -0.4) -> (4.6, -1.4)
Алгоритм планування: Weighted A\*, w = 1.5, 8-зв'язна сітка
Безпечний відступ - 0.7 м
Гранична швидкість - 0.6 м/с
Допустима помилка точки - 0.20 м
Згладжування - до припинення змін
Досліджуваний параметр - безпечний відступ: 0.6 / 0.7 / 0.8 м

## Вимоги

- Ubuntu 22.04, ROS 2 Humble
- Gazebo Harmonic
- ArduPilot SITL з інтеграцією ROS 2 і Gazebo, зібраний у робочому просторі ~/ardu_ws (пакети ardupilot_sitl, ardupilot_gz_bringup, ardupilot_gz_gazebo, ardupilot_msgs). Скрипти шукають його саме в цьому каталозі.
- ros-humble-slam-toolbox
- Python: numpy, pyyaml, pytest, pytest-cov

## Структура

```
scripts/                  скрипти запуску симулятора, сценаріїв T1–T6, зупинки і тестів
src/uav_nav/
  config/mission_params.yaml   параметри місії: точки, відступ, швидкість, тайм-аути
  config/slam_params.yaml      параметри slam_toolbox
  launch/navigation.launch.py  запуск SLAM і mission_node
  uav_nav/
    mission_node.py        вузол місії: скінченний автомат станів, керування польотом
    planner.py             Weighted A* на сітці зайнятості
    cell_map.py            сітка зайнятості з розширенням перешкод на безпечний відступ
    smoother.py            згладжування шляху
    path_follower.py       розрахунок швидкості для руху вздовж шляху
    safety_monitor.py      обробка даних LiDAR, виявлення перешкод на шляху
    mission_manager.py     черга контрольних точок і перевірка їх досягнення
    ardupilot_interface.py виклики сервісів ArduPilot (режим, озброєння, зліт)
    metrics_logger.py      запис метрик у CSV і подій у JSONL
    system_check.py        перевірка тем, сервісів і TF (сценарій T1)
    obstacle_spawner.py    створення статичних і динамічних перешкод у Gazebo
  test/                    автоматизовані тести
results/                  результати експериментів (CSV і JSONL)
```

## Збірка

```bash
mkdir -p ~/demo
cd ~/demo
git clone https://github.com/AnastasiaVitiv/course_work.git
cd course_work
source /opt/ros/humble/setup.bash
source ~/ardu_ws/install/setup.bash
colcon build --packages-select uav_nav
```

## Запуск сценаріїв (два термінали)

Термінал 1, симулятор із графічним вікном Gazebo:

```bash
scripts/stop_all.sh
scripts/start_sim.sh
```

Термінал 2, сценарії:
```bash
cd ~/demo/course_work
export KEEP_SIM=1
export MISSION_ARGS="data_timeout_sec:=5.0 map_timeout_sec:=30.0 takeoff_timeout_sec:=600.0"
```

T1 Перевірка тем, сервісів і TF: scripts/t1_system_check.sh
T2 Маршрут без перешкод: scripts/t2_route.sh 0.7
T3 Статична перешкода scripts/t3_static_obstacle.sh 0.7
T4 Динамічна перешкода T4_WAIT_SEC=1800 scripts/t4_dynamic_obstacle.sh 0.7
T6 Статична і динамічна перешкоди T6_WAIT_SEC=1800 scripts/t6_static_and_dynamic.sh 0.7

T5 сам перезапускає симулятор для кожного значення відступу, тому термінал 1 для нього не потрібен. Запускайте його в одному терміналі:

```bash
export MISSION_ARGS="data_timeout_sec:=5.0 map_timeout_sec:=30.0 takeoff_timeout_sec:=600.0"
SIM_SETTLE_SEC=150 scripts/t5_margin_sweep.sh 0.6 0.7 0.8
```

`SIM_SETTLE_SEC=150` дає ArduPilot час знайти GPS перед озброєнням.

### Перешкода в координатах:

Команди для термінала 2. Статична перешкода, створена до зльоту:

```bash
scripts/t3_static_obstacle.sh 0.7 --at X Y
```

Динамічна перешкода, яка з'являється під час польоту, коли дрон підлетить до неї на 3 м:

```bash
T4_WAIT_SEC=1800 scripts/t4_dynamic_obstacle.sh 0.7 --at X Y --trigger-distance 3.0
```


## Змінено контрольні точки

Точки задано як зміщення від старту, ціль обчислюється як 𝑥𝑡𝑎𝑟𝑔𝑒𝑡 = 𝑥0 − ∆𝑥, y𝑡𝑎𝑟𝑔𝑒𝑡 = 𝑦0 − ∆𝑦 . Точки 1, 2, 4 і 5 маршруту R01 лежать лише за 0.50 м від стін лабіринту. Це менше за безпечний відступ 0.7 м, тому вони опиняються в розширеній зоні перешкод і дрон не може їх досягти. Ці точки зсунуто так, щоб до стіни було щонайменше 1.0 м (найбільший досліджуваний відступ 0.8 м плюс допуск 0.2 м). Точка 3 не змінилась.

Точки після зміни:
1 - (5.14; -0.16)
2 - (5.84; 2.16)
3 - (8.2; 0.5) 
4 - (5.85; -0.60) 
5 - (5.3; -1.0) 

## Зупинка

```bash
scripts/stop_all.sh
```

## Тести

```bash
scripts/run_tests.sh
```

Запускає всі тести і виводить покриття коду.

Що перевіряє коженн файл:
test_planner.py Weighted A\*: евристика, обхід стіни, заборона зрізання кутів, відсутність шляху, вплив ваги, 4-зв'язний режим, ціль у зоні перешкоди
test_cell_map.py робить перевірку формули 5 і 6, розширення перешкод на відступ 0.6/0.7/0.8, невідомі клітини, розширення карти, додавання точок LiDAR, пряма видимість
test_smoother.py перевіряє згладжування до припинення змін, згладжування не проходить крізь перешкоду, підрахунок поворотів
test_mission_manager.py формули 3, 4, 8, межа допуску 0.20 м, порядок проходження точок
test_path_follower.py обмеження швидкості, зупинка в межах допуску, поворот у систему дрона, вертикальна швидкість
test_safety_monitor.py відкидання некоректних значень LiDAR, мінімальна відстань, зупинка перед перешкодою, відштовхування, перевірка шляху
test_metrics_logger.py метрики CSV: довжина, перепланування, фактична відстань, похибки точок, успішність
test_ardupilot_interface.py відмова і тайм-аут сервісу, повторні спроби
test_config.py параметри варіанта 29, відхилення хибних параметрів

## Результати

Кожна місія записує в results/:

- experiment_<сценарій>_margin_<відступ>_<дата>.csv - підсумкові метрики: довжина запланованого маршруту, фактична відстань, час планування, розгорнуті клітини, кількість перепланувань, тривалість місії, мінімальна відстань LiDAR, похибка кожної точки, успішність;
- events_<сценарій>_margin_<відступ>_<дата>.jsonl - журнал подій: зміни станів, команди, побудовані маршрути, попередження.

Журнали симулятора записуються в logs/.

## Використані джерела

- ROS 2 Humble: https://docs.ros.org/en/humble/
- ArduPilot, інтерфейс ROS 2 / DDS: https://ardupilot.org/dev/docs/ros2.html
- Gazebo Sim Harmonic: https://gazebosim.org/docs/harmonic
- slam_toolbox: https://github.com/SteveMacenski/slam_toolbox
- Світ maze, модель iris і запуск симулятора iris_maze.launch.py взято з пакетів ardupilot_gz без змін.
