# Единая архитектура автономного роя БПЛА (Swarm + No-GNSS + Obstacle Avoidance + LightTrack/PN)

**Назначение документа:** самодостаточная база знаний для библиотеки Gemini (Gem / NotebookLM / `GEMINI.md`).  
**Целевой автопилот:** `ArduCopter 4.7.2` (`SIYI N7`, рама `QUAD_X_615`, масса `2.27 кг`, `hover_throttle = 0.305`).  
**Целевые бортовые вычислители:** `Rockchip RK3588` (3 ядра NPU) и `Rockchip RK3576` (2 ядра NPU).  
**Связанный код:** `https://github.com/Tairzhan123/lighttrack-pn-rknn` (`unified_autonomy/`, `cbba_swarm_control/`, `wildnavonnx/`, `high_alt_drone_ws/`, `lighttrack_control/`, `cpp/`).

---

## 1. Типичный сценарий миссии

1. Рою БПЛА задаётся область на карте (множество секторов/точек поиска `AREA_SECTOR` и/или целевых точек `POINT_TARGET`).
2. Дроны децентрализованно распределяют задачи по алгоритму **CBBA** (`cbba_swarm_control`), взлетают в разделённые высотные эшелоны (`z = 25 м + (id % 5) * 3 м`) и летят в район по **GNSS** (`EK3_SRC1`).
3. По пути и в районе поиска работает 3D-обход препятствий (`OMPL + 4× dToF APF + Front-Cam TTC + Minimum Snap`, политика `FULL`).
4. При входе в зону подавления или спуфинга GNSS автомат навигации за `1.5 с` переключает `ArduCopter EKF3` на **No-GNSS** (`EK3_SRC2/SRC3`): высокочастотный контур `IMU (1 кГц) + Optical Flow (50 Гц) + дальномер/баро` + абсолютная привязка по спутниковым картам **`WildNav`** (`SuperPoint + LightGlue`, `0.5–1.0 Гц`, 4-DoF RANSAC + гейт Махаланобиса → `VISION_POSITION_ESTIMATE`).
5. В назначенном секторе (`AREA_SEARCH`) запускается **`YOLOv7-tiny RKNN`** (`yolov7_tiny_cap.rknn`) на фронтальной камере; после подтверждения `3 из 5` кадров и выигрыша заявки `TARGET_CLAIMED` в рое ROI передаётся в **`LightTrack INT8 RKNN`**.
6. При переходе в терминальное наведение **`TERMINAL_TRACK_PN`** (`True 3D PN`, `SET_ATTITUDE_TARGET`, `30 FPS`):
   - `FlightCommandArbiter` выполняет безударный перехват (`bumpless handoff`) от `Minimum Snap (PVA/VEL)` к `PN`;
   - политика уклонения переключается на `INHIBIT_FRONT` (отключает передний dToF и фронтальный TTC, чтобы дрон не затормозил перед самой целью на `3.2 м`);
   - `WildNav` ставится на паузу, освобождая 100% NPU/памяти под 30 FPS `LightTrack + PN`.
7. При потере цели (> `2.5 с` после `Spiral Recovery`) или просадке ниже `3.5 м` без захвата управление мгновенно возвращается в `TRAJECTORY` (`OA=FULL`) → набор высоты `REATTACK_CLIMB` (до 2 повторных заходов) → либо `RTB_LAND`.

---

## 2. Главный архитектурный принцип: 3 ортогональных автомата + Единый Арбитр

Чтобы исключить комбинаторный взрыв плоской FSM (`Фаза × Навигация × Уклонение × Связь = 144 состояния`) и гонки команд к автопилоту, система разделена на **три ортогональных автомата** и **единого владельца канала MAVLink (`FlightCommandArbiter`)**:

```mermaid
flowchart TD
    subgraph SWARM["Роевой слой (UDP / CycloneDDS Mesh)"]
        CBBA["SwarmMissionBridge / CBBA\nAREA_SECTOR + POINT_TARGET\nTARGET_CLAIMED + COMMS_ISOLATED"]
    end

    subgraph CORE["Unified Autonomy Core (unified_autonomy/)"]
        HFSM["MissionHFSM\nОркестратор фаз миссии"]
        NAVFSM["NavigationSupervisorFSM\nAnti-Jam + Anti-Spoof + Mahalanobis Gate"]
        OAPOL["ObstacleAvoidancePolicySupervisor\nFULL / SOFT_CORRIDOR / INHIBIT_FRONT"]
        ACQ["TargetAcquisitionPipeline\nYOLOv7-tiny RKNN -> 3/5 Confirm -> ROI"]
        ARB["FlightCommandArbiter\nSingle-Writer MAVLink + 200ms Watchdog"]
    end

    subgraph NAV["Навигация (wildnavonnx + ArduCopter EKF3)"]
        WILD["WildNav Worker\nSuperPoint + LightGlue 0.5-1Hz"]
        EKF["ArduCopter EKF3\nIMU 1kHz + OptFlow 50Hz + Rng/Baro"]
        WILD -->|"VISION_POSITION_ESTIMATE"| EKF
        NAVFSM -->|"MAV_CMD_SET_EKF_SOURCE_SET"| EKF
    end

    subgraph AVOID["Уклонение (high_alt_drone_ws)"]
        OMPL["Global Planner OMPL\nOctoMap + Temp Obstacles"]
        APF["Local Planner APF\n4x dToF + Front-Cam TTC + Neighbors"]
        SNAP["Minimum Snap Adapter\nPVA / VEL / HOLD"]
        OMPL --> SNAP
        APF --> SNAP
        APF -->|"/replan_request"| OMPL
    end

    subgraph TERM["Терминальный контур 30 FPS (lighttrack_control / cpp)"]
        YOLO["YOLOv7-tiny RKNN\n6-10 FPS (SEARCH)"]
        LT["LightTrack INT8 RKNN\nBoxGuard + Spiral Recovery"]
        PN["ContinuousEKF + PixelScaleEKF\n+ True 3D PN + FOV Guard"]
        YOLO --> ACQ
        ACQ -->|"Confirmed ROI"| LT
        LT --> PN
    end

    FCU["ArduCopter 4.7.2 (SIYI N7)\nUART 921600 + TIMESYNC"]

    CBBA <--> HFSM
    EKF --> NAVFSM
    EKF --> HFSM
    EKF --> OMPL
    EKF --> APF
    EKF --> WILD
    HFSM --> OAPOL
    OAPOL --> APF
    HFSM --> OMPL
    HFSM --> LT
    HFSM --> ARB
    SNAP -->|"SET_POSITION_TARGET_LOCAL_NED"| ARB
    PN -->|"SET_ATTITUDE_TARGET"| ARB
    ARB --> FCU
    FCU --> EKF
    FCU -->|"ATTITUDE 100Hz"| PN
```

---

## 3. Автомат 1: `MissionHFSM`

```mermaid
stateDiagram-v2
    [*] --> INIT
    INIT --> PREFLIGHT_SYNC: "Sensors + EKF + RKNN Ready"
    PREFLIGHT_SYNC --> SWARM_AUCTION: "Mission Area Loaded"
    SWARM_AUCTION --> TAKEOFF: "CBBA Converged / Isolated Fallback"
    TAKEOFF --> TRANSIT_TO_AREA: "Reached Transit Altitude Layer"
    TRANSIT_TO_AREA --> AREA_SEARCH: "Arrived Assigned Sector (<= 8 m)"
    AREA_SEARCH --> TARGET_VERIFY: "YOLO-RKNN Candidate"
    TARGET_VERIFY --> AREA_SEARCH: "Rejected / Already Claimed"
    TARGET_VERIFY --> TERMINAL_TRACK_PN: "3/5 Confirmed + Claim Won"
    AREA_SEARCH --> TRANSIT_TO_AREA: "Sector Cleared -> Next Task"
    AREA_SEARCH --> RTB_LAND: "All Tasks Done / Low Battery (<= 22%)"
    TERMINAL_TRACK_PN --> IMPACT_DONE: "Terminal Commit (<= 6 m) / Impact"
    TERMINAL_TRACK_PN --> REATTACK_CLIMB: "Target Lost > 2.5s / AGL < 3.5m"
    REATTACK_CLIMB --> AREA_SEARCH: "Safe Altitude Reached (22 m)"
    REATTACK_CLIMB --> RTB_LAND: "Max Reattacks (2) / Low Battery"
    TRANSIT_TO_AREA --> RTB_LAND: "Low Battery / Operator Abort"
    INIT --> EMERGENCY_LAND: "Critical Fault / Batt <= 12%"
    TAKEOFF --> EMERGENCY_LAND: "Critical Fault / Batt <= 12%"
    TRANSIT_TO_AREA --> EMERGENCY_LAND: "Critical Fault / Batt <= 12%"
    AREA_SEARCH --> EMERGENCY_LAND: "Critical Fault / Batt <= 12%"
    REATTACK_CLIMB --> EMERGENCY_LAND: "Critical Fault / Batt <= 12%"
```

Внутри `TERMINAL_TRACK_PN` работают подсостояния `LightTrack`:
`LT_INIT → LT_FLIGHT (5 стабильных кадров) → LT_COORDINATE ↔ LT_RECOVERY (Spiral Recovery)`.

---

## 4. Автомат 2: `NavigationSupervisorFSM` (GNSS ↔ Антиспуфинг ↔ OptFlow + WildNav)

```mermaid
stateDiagram-v2
    [*] --> NAV_GNSS_PRIMARY
    NAV_GNSS_PRIMARY --> NAV_GNSS_SUSPECT: "Sats < 6 OR HDOP > 2.5 OR\n|v_gps - v_of| > 3.0 m/s OR\nGPS Jump > 15 m OR GPS-WildNav > 45 m"
    NAV_GNSS_SUSPECT --> NAV_GNSS_PRIMARY: "Clean > 3.0 s"
    NAV_GNSS_SUSPECT --> NAV_MAP_AIDED: "Fault > 1.5 s + WildNav Valid"
    NAV_GNSS_SUSPECT --> NAV_DEAD_RECKONING: "Fault > 1.5 s + No WildNav"
    NAV_DEAD_RECKONING --> NAV_MAP_AIDED: "2 Consecutive WildNav Fixes"
    NAV_MAP_AIDED --> NAV_DEAD_RECKONING: "No WildNav Fix > 15 s"
    NAV_MAP_AIDED --> NAV_GNSS_PRIMARY: "Clean > 12 s + |v_gps - v_of| < 1.5 m/s + |p_gps - p_ekf| < 25 m"
    NAV_DEAD_RECKONING --> NAV_GNSS_PRIMARY: "Clean > 12 s + |v_gps - v_of| < 1.5 m/s"
    NAV_DEAD_RECKONING --> NAV_ATTITUDE_ONLY: "OptFlow Quality < 30% > 5 s"
    NAV_ATTITUDE_ONLY --> NAV_DEAD_RECKONING: "OptFlow Restored"
```

### Ключевые правила навигационного фьюжна (ArduCopter EKF3)
- **Карта источников `MAV_CMD_SET_EKF_SOURCE_SET`:**
  - `EK3_SRC1` (`NAV_GNSS_PRIMARY`, `NAV_GNSS_SUSPECT`): `POSXY=GPS`, `VELXY=GPS`, `POSZ=Baro`, `YAW=Compass/GSF`.
  - `EK3_SRC2` (`NAV_MAP_AIDED`): `POSXY=ExternalNav (WildNav)`, `VELXY=OpticalFlow`, `POSZ=RangeFinder/Baro`, `YAW=Compass/GSF`.
  - `EK3_SRC3` (`NAV_DEAD_RECKONING`): `POSXY=None`, `VELXY=OpticalFlow`, `POSZ=RangeFinder/Baro`, `YAW=Compass/GSF`.
- **Фильтрация измерений `WildNav` (`evaluate_wildnav_fix`):**
  - 4-DoF similarity RANSAC (`estimateAffinePartial2D`): `inliers >= 25`, `scale_ratio ∈ [0.85, 1.15]`.
  - Динамическая ковариация: `sigma_xy = clamp(12.0 * (50 / max(inliers, 25)) * max(1.0, reproj/1.5), 5.0, 35.0)` м.
  - Гейт Махаланобиса: `(dx^2 + dy^2) / (ekf_std_xy^2 + sigma_xy^2) <= 9.21` (`chi2_99` для 2 DoF).
  - Тайл для поиска в `UniversalTileSystem` выбирается по **текущей оценке EKF3**, а не по последнему кадру WildNav.
- **Асимметричный гистерезис:** быстрый уход из GNSS (`1.5 с`) от спуфера; медленный возврат (`12.0 с`) только при согласовании скорости GPS с Optical Flow (`< 1.5 м/с`) и позиции с EKF (`< 25 м`).

---

## 5. Автомат 3: Политика уклонения (`ObstacleAvoidancePolicySupervisor`) и Арбитр (`FlightCommandArbiter`)

| Фаза миссии | Политика `OAPolicy` | Передний dToF + Front-Cam TTC | Боковые dToF | Разрешён `HOLD` |
| :--- | :--- | :--- | :--- | :--- |
| `TAKEOFF`, `TRANSIT`, `AREA_SEARCH`, `REATTACK_CLIMB`, `RTB` | **`FULL`** | Вкл | Вкл | Да |
| `TERMINAL_TRACK_PN` (`LT_FLIGHT`, дистанция `> 25 м`) | **`SOFT_CORRIDOR`** | Выкл | Вкл (`min_agl = 4.0 м`) | Нет |
| `TERMINAL_TRACK_PN` (`LT_COORDINATE` или дистанция `<= 25 м`) | **`INHIBIT_FRONT`** | **Выкл** | Выкл | Нет |

### Гарантии `FlightCommandArbiter`
1. **Single-Writer:** одновременно активен строго один слот (`IDLE`, `TRAJECTORY`, `PN_TERMINAL`, `SAFE_HOLD`).
2. **Bumpless Handoff:** при переключении `TRAJECTORY → PN_TERMINAL` передаёт актуальный `hover_thrust`, `(roll, pitch, yaw)` и `(vx, vy, vz)` в PN-контроллер.
3. **Watchdog `200 мс`:** при пропадании валидных сетпоинтов или поступлении `NaN` от активного контроллера мгновенно переводит дрон в `SAFE_HOLD` (`vx=vy=vz=0`).
4. **Ограничения безопасности:** клэмп крена/тангажа `±0.75 рад` и газа `[0.08, 0.92]`.

---

## 6. Распределение роя (`SwarmMissionBridge` / CBBA) и `TargetAcquisitionPipeline`

- **Оценка ставок CBBA:** используется **кумулятивная дистанция прилёта** (`arrival_dist = cum_dist + dist(cur_pos, task_pos)`), приоритет задачи (`POINT_TARGET` получает `+1000`), запас батареи и штраф длины бандла — исключает монополизацию всех секторов одним дроном.
- **Отказ 1 дрона vs Глушение связи:**
  - `STATE_EMERGENCY` или таймаут `> 6.0 с` одного узла (при живых остальных) → переаукцион его невыполненных задач среди выживших.
  - Тишина от **всех** соседей `> 5.0 с` → `COMMS_ISOLATED`: заморозка локального бандла, автономное завершение своих секторов без захвата чужих.
- **Подтверждение цели (`YOLOv7-tiny RKNN → LightTrack`):**
  - Разрешённые классы (`vehicle`, `truck`, `target`, `tank`, `person`), `confidence >= 0.55`, площадь `>= 400 px²` и `<= 55%` кадра.
  - Временное подтверждение `K=3` из `N=5` кадров (IoU `>= 0.25` или близость центров) + дедупликация по радиусу `15 м` относительно `TARGET_CLAIMED` других дронов.

---

## 7. Профили плат и распределение NPU (`RK3588` vs `RK3576`)

| Параметр | `configs/unified.rk3588.json` (3 ядра NPU) | `configs/unified.rk3576.json` (2 ядра NPU) |
| :--- | :--- | :--- |
| `YOLO` в `AREA_SEARCH` | `NPU_CORE_0` (`yolov7_tiny_cap.rknn`, `10 Гц`) | `NPU_CORE_0` (`yolov7_tiny_cap.rknn`, `6 Гц`) |
| `LightTrack` в `TERMINAL_PN` | `CORE_0` (`update` 30 FPS) + `CORE_1` (`init`) | `CORE_0` (`x_model` 30 FPS) + `CORE_1` (`z_model`) |
| `WildNav` (`SuperPoint + LightGlue`) | `CORE_1 + CORE_2` (`1.0 Гц` No-GNSS / `0.33 Гц` anti-spoof) | `CORE_1` (`0.5 Гц` No-GNSS / `0.25 Гц` anti-spoof) |
| `WildNav` в `TERMINAL_PN` | **Пауза** (`pause_wildnav_in_terminal: true`) | **Пауза** (`pause_wildnav_in_terminal: true`) |

---

## 8. Аппаратный состав (BOM) для стенда и полевого прогона

### 8.1 Настольный прогон (HITL / Bench, без пропеллеров)
- Плата **RK3588** или **RK3576** с охлаждением и силовым **BEC 5V / 5–6A** (не от BEC полётника).
- Полётник **SIYI N7** (`ArduCopter 4.7.2`, USB `/dev/ttyACM0` или UART `TELEM2` `921600`).
- Фронтальная камера (`1280×720`/`1920×1080` `30–60 FPS`) + надирная камера (`640×480`+, HFOV `~80°`) или датасет.
- ПК/станция (`Mac` или `192.168.50.18` RTX 4090) по Ethernet/Wi-Fi.

### 8.2 Полный борт 1 дрона (`QUAD_X_615`, `2.27 кг`, 6S LiPo)
- **Компаньон:** `RK3588` (оптимально) или `RK3576`, eMMC/NVMe `32–64 ГБ` (предзагруженные спутниковые тайлы района + `.rknn` модели + логи).
- **Навигация:** GNSS+компас (`EK3_SRC1`) + модуль **Optical Flow + лазерный дальномер вниз** (`50 Гц` → в `SIYI N7`; для высоты перелёта `20–30 м` дальномер должен работать минимум на **`35–40 м`**, например `TF02-Pro` / `LW20/C` + `MTF-01`/`HereFlow`) + надирная RGB-камера (`camera_down`, `80°` HFOV) на виброразвязке.
- **Уклонение:** `4× dToF VB22A (20 м)` или `VB10A (9 м)` (`50 Гц`, перед/зад/лево/право) + фронтальная камера (`camera_front`).
- **Связь и безопасность:** RC-пульт с тумблером аварийного выхода в `LOITER`/`STABILIZE`; экранированный UART `921600`; параметры `EK3_SRC1/2/3`, `VISO_TYPE=1`, `MOT_THST_HOVER = 0.305`.

### 8.3 Дополнительно для роя (2–3+ дрона)
- **Mesh-радио на каждый борт** (`50–100 Кбит/с` UDP/IP под `CycloneDDS` `/swarm/consensus`): Wi-Fi 5 ГГц `802.11s/batman-adv` (`300–500 м`) или IP Mesh (`Microhard / Doodle Labs / Silvus` на `1–10+ км`) + GCS-ноутбук в той же подсети.

---

## 9. Матрица отказов и проверенная базовая линия

| Сбой | Детекция | Реакция |
| :--- | :--- | :--- |
| **GPS-спуфинг** | `\|v_gps - v_of\| > 3 м/с` или скачок `> 15 м` или GPS vs WildNav `> 45 м` | За `1.5 с` переход на `EK3_SRC2/3`, возврат только после `12 с` согласованного GNSS |
| **Вода/снег/ночь (нет фичей WildNav)** | `inliers < 25` или отказ Mahalanobis `> 15 с` | Переход в `NAV_DEAD_RECKONING` (`OptFlow + IMU`), плавный захват тайла при появлении ориентиров |
| **Потеря Optical Flow** | `quality < 30%` `> 5 с` | `NAV_ATTITUDE_ONLY` → при низкой батарее `EMERGENCY_LAND` |
| **Глушение mesh-связи** | Все соседи молчат `> 5 с` | `COMMS_ISOLATED` (заморозка своего бандла) |
| **Отказ 1 дрона** | `STATE_EMERGENCY` или таймаут `> 6 с` | CBBA переаукцион его задач среди живых дронов |
| **Зависание контроллера** | Нет сетпоинта `> 200 мс` | `FlightCommandArbiter` → `SAFE_HOLD` |
| **Потеря цели в PN** | Нет lock `> 2.5 с` или `AGL < 3.5 м` без lock | `TRAJECTORY` + `OA=FULL` → `REATTACK_CLIMB` (до 2 попыток) |

### Подтверждённые результаты верификации
- **`unified_autonomy/` (macOS):** `11/11` `pytest` passed; сквозная 3-дронная симуляция (`sim_runner.py --platform rk3588|rk3576`) подтвердила эшелонирование, антиспуфинг `EK3_SRC1 → SRC2` (ошибка EKF `2.28–3.62 м`), `YOLO-RKNN → TARGET_CLAIMED`, `OA=INHIBIT_FRONT`, `WildNav=paused`, `REATTACK_CLIMB` и `COMMS_ISOLATED`.
- **Регрессия всех 4 модулей на macOS:** `32/32` `pytest` passed (`unified_autonomy` 11 + `cbba_swarm_control` 6 + `wildnavonnx` 9 + `high_alt_drone_ws` 6).
- **Gazebo + RTX 4090 (`192.168.50.18`):** 10-дронный CBBA (`28.98 с`, `33/35` секторов, живой отказ `drone3` и перехват); 993-кадровый бенчмарк `wildnavonnx` (`21.80 м` средняя ошибка, выбросы `>= 60 м` снижены на `-69%`); 3 сквозных городских пролёта `high_alt_drone_ws` (`0` аварий, точность финиша `0.03–0.07 м`).
