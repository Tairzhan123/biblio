# Автономный облёт препятствий БПЛА: справочник архитектуры, алгоритмов и аппаратных требований

**Назначение документа:** самодостаточная база знаний для библиотеки Gemini (Gem / NotebookLM / `GEMINI.md`).  
**Рабочее пространство:** `high_alt_drone_ws` (ROS 2 Humble + ArduCopter + MAVROS + Ignition Gazebo Fortress).  
**Связанная единая архитектура роя:** `docs/UNIFIED_ARCHITECTURE.md` (`CBBA + WildNav + Obstacle Avoidance + LightTrack/PN`).

---

## 1. Обзор системы

Стек автономного облёта препятствий обеспечивает безопасный полёт мультироторного БПЛА (масса ~2.2 кг) в плотной городской среде с динамически появляющимися препятствиями.

Система построена по трёхуровневой схеме:
1. **Глобальный планировщик (`global_planner_ompl.py`)** — строит коллизионно-безопасный 3D-маршрут по карте `OctoMap` с помощью `OMPL Informed RRT*` и учитывает временные препятствия, обнаруженные датчиками на борту.
2. **Локальный планировщик (`local_planner_apf.py` + `visual_obstacle_avoidance.py`)** — в реальном времени (20 Гц) объединяет показания **4 узколучевых dToF-дальномеров** (`50 Гц`) и **фронтальной RGB-камеры** (`640×480 @ 15 Гц`, чистый NumPy, оптический поток + Time-to-Collision) для вычисления вектора отталкивания APF, динамического коэффициента торможения `safety_scale` и триггера перепланирования `/replan_request`.
3. **Адаптер траектории (`path_to_trajectory_adapter.py`)** — строит гладкую траекторию **Minimum Snap** под динамику дрона `2.2 кг / TWR ≈ 2.04` и управляет автопилотом `ArduCopter` через MAVROS, автоматически переключая режимы **`PVA` ↔ `VEL` ↔ `HOLD`**.

```mermaid
flowchart LR
    GOAL["/goal_pose\n(map)"] --> OMPL["global_planner_ompl.py\nOMPL Informed RRT*\n+ OctoMap + TempObs"]
    OCTO["OctoMap Server\ncity_map.bt"] --> OMPL
    OMPL -->|"/planned_path\n(TRANSIENT_LOCAL)"| SNAP["path_to_trajectory_adapter.py\nMinimum Snap + PVA/VEL/HOLD"]
    OMPL -->|"/planned_path"| APF["local_planner_apf.py\n4x dToF + APF + Memory"]

    DTOF["4x dToF VB22A\n50 Hz, 3 deg FOV"] --> APF
    CAM["Front RGB 640x480@15Hz\nvisual_obstacle_avoidance.py\n2-lvl LK Flow + TTC"] --> APF

    APF -->|"/apf_repulsive_vec\n/apf_safety_scale"| SNAP
    APF -->|"/replan_request\n/apf_detected_obstacles"| OMPL
    SNAP -->|"/replan_request"| OMPL

    SNAP -->|"/mavros/setpoint_raw/local\n20 Hz"| MAVROS["MAVROS\nUDP 14550 / UART 921600"]
    MAVROS <--> FCU["ArduCopter EKF3\nIMU 1 kHz"]
    MAVROS -->|"/mavros/local_position/pose\n/velocity_local"| OMPL
    MAVROS --> APF
    MAVROS --> SNAP
```

---

## 2. Системы координат и ROS 2 интерфейсы

| Система / Топик | Тип / Значение | Назначение |
|---|---|---|
| `map -> odom` | Статическая TF `(20.0, 0.0, 0.0, yaw = -π/2)` | В симуляции `city_osm_roundabout_combined.world` координаты Gazebo совпадают 1:1 с `map`; дрон стартует в `map=(20, 0, 0.2)`, `odom=(0, 0, 0)`. |
| `/goal_pose` | `geometry_msgs/PoseStamped` (`map`) | Входная целевая точка миссии. |
| `/planned_path` | `nav_msgs/Path` (`RELIABLE + TRANSIENT_LOCAL`) | Глобальный маршрут от OMPL (latched-публикация, безопасна к перезапуску подписчиков). |
| `/dtof/{front,back,left,right}` | `sensor_msgs/Range` (`50 Гц`) | 4 направленных дальномера (FOV 3°, диапазон `0.08–20.0 м` для VB22A или `0.08–9.0 м` для VB10A). |
| `/camera/front/image_raw` | `sensor_msgs/Image` (`640×480 rgb8 @ 15 Гц`) | Фронтальная камера (HFOV 80°) для закрытия 87° слепых зон между лучами dToF. |
| `/camera/front/obstacle_sectors` | `std_msgs/Float32MultiArray` | Диагностика 5 секторов фронтальной камеры: `[far_left, mid_left, center, mid_right, far_right]` (метры или `inf`). |
| `/apf_repulsive_vec` | `geometry_msgs/Vector3Stamped` | Суммарный вектор отталкивания APF в `map`. |
| `/apf_safety_scale` | `std_msgs/Float32` (`0.0..1.0`) | Масштаб продольной скорости (торможение / экстренный останов). |
| `/replan_request` | `std_msgs/String` (`depth=1`) | Запрос на динамическое перепланирование OMPL (с фильтрацией устаревших меток времени). |
| `/apf_detected_obstacles` | `geometry_msgs/PoseArray` | Список запомненных 3D-точек препятствий для регистрации в OMPL как временных цилиндров. |
| `/mavros/setpoint_raw/local` | `mavros_msgs/PositionTarget` (`20 Гц`) | Выходная команда управления на ArduCopter (`GUIDED`). |

---

## 3. Описание алгоритмов и проверенные параметры

### 3.1. Глобальный планировщик (`global_planner_ompl.py`)
- **Метод:** `OMPL Informed RRT*` с динамическими границами бокса вокруг старта/цели (`xy_bounds_margin = 80.0 м`), шагом проверки коллизий `collision_check_step = 0.25 м` и ограничением высоты `Z ∈ [0.50, 5.00] м`.
- **Запасы безопасности:** горизонтальный `safety_margin = 1.0 м`, вертикальные `vertical_clearance_down = 1.2 м`, `vertical_clearance_up = 0.8 м`.
- **Время решения:** первичный поиск `solve_time = 3.0 с`, быстрый динамический реплан `replan_solve_time = 1.2 с`, максимум `12.0 с`.
- **Временные препятствия:** радиус `temp_obstacle_radius = 3.0 м` (до `3.8 м`, глубина смещения `0.9 м`, полувысота `3.0 м`, TTL `90.0 с`, максимум `40` точек). Радиус около текущей позиции старта сжимается до `min(temp_obstacle_radius, dist_start_xy - 0.25)`, чтобы не блокировать стартовое состояние.
- **Выравнивание высоты:** `_flatten_level_path_z()` проверяет линейную интерполяцию высоты без искусственного порога `|ΔZ|`, устраняя паразитные просадки по `Z` на наборе/снижении.
- **Защиты:** явная проверка `validity_checker.isValid(start_state)` в `_is_current_path_valid_from()`, сброс кулдауна реплана на новом `/goal_pose`, защита от `NaN/Inf`.

### 3.2. Локальный планировщик APF (`local_planner_apf.py`)
- **Фильтрация dToF (`DToFBeamFilter`):** медианное окно, EMA-сглаживание, мёртвая зона по скорости сближения `delta_r > 0.025 м` + мягкий EMA `0.2/0.8` (гасит гауссов шум 2.5 см на 50 Гц).
- **Дистанции и торможение:**
  - `influence_distance = 7.5 м`, `repulsion_distance = 3.2 м`, `braking_distance = 3.2 м`, `emergency_stop_distance = 1.3 м`.
  - Боковые пороги: `lateral_braking_distance = 1.4 м`, `lateral_estop_distance = 0.65 м`.
  - Физическое торможение с учётом задержки контура: `brake_decel = 1.25 м/с²`, `control_latency_sec = 0.40 с`.
  - Коэффициенты: `k_rep = 3.5`, `k_closing = 0.55`, `lateral_escape_gain = 0.6`, `max_repulsive_norm = 2.5`.
- **Память препятствий:** `obstacle_memory_sec = 4.5 с`, до `24` точек, слияние `0.6 м`, затухание `tau = 2.0 с`.
- **Триггеры глобального реплана:**
  - Ранний фронтальный реплан на ходу: `early_replan_front_distance = 3.5 м`, `early_replan_confirm_sec = 0.7 с`.
  - Остановка перед препятствием: `replan_stop_timeout = 1.8 с`, `replan_stuck_timeout = 3.5 с`, `replan_safety_scale_threshold = 0.48`, `replan_cooldown_sec = 8.0 с`.

### 3.3. Визуальное уклонение по фронтальной камере (`visual_obstacle_avoidance.py`)
Модуль написан на **чистом NumPy** (без OpenCV и без нейросетей), время обработки кадра `~1–3 мс` на x86 / `~5–12 мс` на ARM Cortex-A76.
- **Предобработка:** антиалиасинговое уменьшение `640×480 -> 80×60` через блочное усреднение `8×8` + сепарабельное сглаживание `[1, 2, 1]/4` (устраняет муар и алиасинг на текстурах фасадов/дороги).
- **Компенсация вращения:** перед расчётом потока кадр `I0` перепроецируется по известным приращениям курса и тангажа из EKF3 (`du_rot = +fx·Δyaw·(1+xn²)`, `dv_rot = -fy·Δpitch·(1+yn²)`).
- **Оптический поток:** 2-уровневый пирамидальный Lucas-Kanade (`30×40 -> 60×80`) в полосе горизонта **`y ∈ [0.25H, 0.58H]`** (исключает землю при наклоне вперёд). Поддерживаются как 2D-углы (`min_corner_eig = 2e-3`), так и 1D вертикальные рёбра зданий/столбов (`min_edge_energy = 6e-3`).
- **Агрегация и подавление ложных срабатываний (после живой калибровки в Gazebo):**
  - 5 горизонтальных секторов на `80°` HFOV: `far_left`, `mid_left`, `center`, `mid_right`, `far_right`.
  - Полная медиана по всем текстурированным пикселям сектора (`depth_quantile = 0.50`), когерентность расширения `min_coherence_frac = 0.55`, подтверждение `min_confirm_frames = 3` кадров подряд, EMA `alpha = 0.40`.
  - Жёсткие ворота движения: `min_fwd_speed = 0.60 м/с`, `max_yaw_rate = 0.22 рад/с`, `max_pitch_rate = 0.25 рад/с`.
  - **Кросс-проверка центрального сектора:** если `dtof_front` явно видит свободный проход (`d > 6 м`), центральный сектор камеры не вызывает ложное торможение.
  - **Интеграция в APF:** `camera_influence_distance = 4.5 м`, `camera_braking_distance = 3.2 м`, `camera_min_safety_scale = 0.40` (камера мягко снижает скорость и уводит в сторону в `VEL`, не вызывая ложных жёстких `HOLD`), `camera_repulsion_gain = 1.0`, `camera_max_repulsion = 1.2`, `camera_export_to_memory = False` (монокулярный шум не засоряет временные препятствия OMPL).

### 3.4. Адаптер Minimum Snap (`path_to_trajectory_adapter.py`)
- **Динамический профиль (`2.200 кг / TWR ≈ 2.04`):** `cruise_speed = 2.2 м/с`, `max_speed = 2.5 м/с`, `max_accel = 1.3 м/с²`, `max_jerk = 2.0 м/с³`, `max_z_speed = 1.2 м/с`, `max_yaw_rate = 0.45 рад/с`.
- **Режимы трекинга (с гистерезисом и дребезгоподавлением):**
  - **`PVA`** — основной режим точного следования по Minimum Snap (`Position + Velocity + Acceleration`).
  - **`VEL`** — активируется при срабатывании APF (`safety_scale < 0.78` или `|apf| > 0.20`), возврат в `PVA` при `safety_scale > 0.92` и `|apf| < 0.08` (дебаунс `0.20 с`).
  - **`HOLD`** — удержание позиции при критической близости (`safety_scale < 0.15`, выход при `> 0.35`, дебаунс `0.15 с`).

---

## 4. Требования к вычислительным и аппаратным мощностям физического дрона

### 4.1. Нагрузка на бортовой компьютер (Companion Computer)

Для текущего стека **GPU/NPU не требуются** — всё работает на CPU:

| Узел | Частота | Нагрузка CPU | RAM | GPU / NPU |
|---|---|---|---|---|
| **MAVROS** (UART 921600 / USB) | 50 Гц | ~0.2–0.3 ядра | ~120 МБ | не нужен |
| **OctoMap Server** | 1–5 Гц | ~0.1–0.2 ядра | ~150–400 МБ | не нужен |
| **`global_planner_ompl.py`** (C++ OMPL) | на реплане | 1 ядро в пике (`1.2–3.0 с`) | ~150–300 МБ | не нужен |
| **`local_planner_apf.py` + `visual_obstacle_avoidance.py`** | 20 Гц / 15 Гц | ~0.3–0.5 ядра ARM | ~150 МБ | не нужен |
| **`path_to_trajectory_adapter.py`** | 20 Гц | <0.1 ядра | ~80 МБ | не нужен |
| **ROS 2 DDS + драйверы камер и dToF** | 15–50 Гц | ~0.3–0.5 ядра | ~300 МБ | не нужен |
| **Итого на борту** | — | **~1.2–1.5 ядра постоянно, 2.5–3 в пике** | **~1.0–1.5 ГБ** | **опционально** |

### 4.2. Выбор бортового компьютера

| Класс | CPU / RAM | NPU / GPU | Потребление | Комментарий |
|---|---|---|---|---|
| **Минимум** (Raspberry Pi 4 4GB) | 4× Cortex-A72 @ 1.8 ГГц, 4 ГБ | нет | 6–10 Вт | Работает впритык; реплан OMPL `2–4 с`, без запаса под нейросети. |
| **Оптимум (CPU + запас под RKNN)** — **RK3588 / RK3588S** (Orange Pi 5, Radxa Rock 5B) | 4×A76 + 4×A55, 8 ГБ | **6 TOPS NPU** | 6–12 Вт | Загрузка текущим стеком ~20–30%, реплан `≤1.5 с`, есть NPU для YOLO / LightTrack / WildNav / нейросетевой глубины. |
| **Компактный NPU-вариант** — **RK3576** | 4×A72 + 4×A53, 8 ГБ | **6 TOPS NPU** | 5–9 Вт | Поддерживается целевой унифицированной архитектурой `unified_autonomy`. |
| **Оптимум (CPU-only)** — **Raspberry Pi 5 (4–8 ГБ)** | 4× Cortex-A76 @ 2.4 ГГц, 4–8 ГБ | нет | 6–12 Вт | Быстрый CPU для OMPL + NumPy, но без NPU. |
| **Тяжёлое зрение / VIO** — **NVIDIA Jetson Orin Nano (8 ГБ)** | 6× Cortex-A78AE, 8 ГБ | 40–67 TOPS GPU | 10–15 Вт | Избыточен для текущего стека, но идеален под плотный SLAM/VIO и тяжёлые сети. |

**Обязательные интерфейсы бортового ПК:**
- `1× UART (921600 бод)` или USB → полётный контроллер (`MAVLink`).
- `2× CSI` или `2× USB 3.0` → передняя и нижняя камеры (`640×480 @ 15–30 Гц`; крайне желателен **global shutter** для стабильного оптического потока при вибрациях).
- `UART / I2C / CAN` (или MCU-мультиплексор STM32/RP2040) → опрос `4× dToF @ 50 Гц`.
- Отдельный стабилизированный BEC `5V / 3–5A` (`10–18 Вт`).

### 4.3. Аппаратный профиль физического дрона (`drone_hardware.yaml`)
- **Рама и масса:** класс 450–500 мм (бокс `0.47×0.47×0.23 м`), целевая взлётная масса **`2.200 кг`**.
- **ВМГ и тяга:** **`TWR ≥ 2.0`** (общая тяга ≥ `4.4 кгс`, газ висения ~45–52%) — необходимо для гарантированного экстренного торможения `a_brake = 1.25 м/с²`.
- **Полётный контроллер:** STM32H7 (`Pixhawk 6C/6X`, `Cube Orange+`, `Matek H743`), прошивка **ArduPilot Copter** (`EKF3`, IMU `1000 Гц`).
- **Датчики:** `4× dToF Surertech VB22A` (`0.08–20 м`, FOV 3°, 50 Гц, ~2 г) на верхней площадке выше винтов + `2× RGB-камеры` (`640×480 @ 15 Гц`).
- **Батарея:** LiPo 4S–6S `4500–6000 мАч` (~15–25 мин полёта; бортовой ПК ~15 Вт потребляет <5% от мощности висения ~250–350 Вт).
- **Локализация без GPS:** при работе в условиях подавления GNSS требуется VIO / `WildNav + OpticalFlow` (`EK3_SRC2/SRC3`, см. `docs/UNIFIED_ARCHITECTURE.md`), что добавляет ~1–1.5 ядра CPU или 1 ядро NPU.

---

## 5. Архитектурные инварианты и правила эксплуатации симуляции

1. **Не упрощать и не менять мир города** `city_osm_roundabout_combined.world` и 3D-меш `model.dae`.
2. **Ignition Gazebo запускается с активным GUI** (без headless `-s`).
3. **Не менять порты связки:** `Gazebo (9002) <-> ArduPilot SITL (5760) <-> MAVProxy <-> MAVROS (14550)`.
4. **Физика lockstep:** в `drone_hardware.yaml` и `iris_lidar.sdf` сохранять `lock_step = 1`, `imu_update_rate_hz = 1000.0` и эталонную инерцию роторов `(9.75e-06, 0.000166704, 0.000167604)`.
5. **Запуск ArduCopter SITL по SSH:** ArduPilot SITL завершается при закрытии родительского процесса (`PPID`). Всегда запускать стек в постоянной `tmux`-сессии (например, `twincopy_sim`), а камеру Gazebo привязывать к дрону через `/gui/follow` (`data: "drone_1"`).

---

## 6. Верификация и подтверждённые результаты

- **Автотесты (`pytest`):**
  - `test_config_and_sdf_consistency.py` — 6/6 проверок (`py_compile`, SDF/YAML-инварианты, чистота ROS 2 упаковки, QoS, переносимость launch).
  - `test_obstacle_avoidance_stack.py` — 9/9 поведенческих тестов (`MinimumSnapTrajectory`, `DToFBeamFilter`, `LocalPlannerAPF`, `PathToTrajectoryAdapter`, `GlobalPlannerOMPL`, 3D-тесты фронтальной камеры включая шум открытой улицы и повороты по `yaw`).
  - Общий прогон репозитория: **91/91** (и **15/15** в пакете планирования после живой калибровки камеры), сборка `colcon build --symlink-install`: **9/9 пакетов**.
- **Живые пролёты в Gazebo (`high_alt_drone_ws_twincopy`):**
  - **Городской пролёт `map (20, 0, 4) -> (-40, -10, 4)`:** маршрут OMPL `95.37 м` (7 точек, `goal_err = 0.000 м`), Minimum Snap `T = 66.74 с`, ошибка трекинга `lag = 0.07–0.17 м`, высота `3.98–4.00 м`, финишная точность **2 см**.
  - **Динамический облёт заспавненной стены `dyn_obstacle_test` (`2.6×7.5 м` в `14 м` прямо на обратном курсе):**
    1. APF обнаружил препятствие на подходе (`safety_scale = 0.00`, `rep_norm = 0.93`, `obstacles = 4`) и за `0.7 с` инициировал `frontal_obstacle_early_replan`.
    2. OMPL зарегистрировал 4 временных препятствия (`r = 2.64..3.00 м`) и перестроил обход за **1.20 с** (`goal_err = 0.000 м`).
    3. На огибании края стены APF удержал безопасный зазор (`VEL -> HOLD`), инициировал уточняющий `obstacle_stopped_replan` (**1.20 с**, 6 точек), после чего дрон чисто прошёл препятствие и вернулся в `PVA` (`lag = 0.07–0.12 м`, высота `4.00 м`, **0 столкновений**).
