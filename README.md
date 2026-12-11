# Biblio — Библиотека знаний для Gemini (БПЛА: Рой, No-GNSS, Уклонение, LightTrack + PN)

Коллекция самодостаточных Markdown-справочников для загрузки в **Gemini / Gem / NotebookLM / `GEMINI.md`**. Каждый документ содержит архитектуру, алгоритмы, проверенные параметры, интерфейсы, требования к железу и результаты верификации.

## Состав библиотеки

| Файл | Область | Основной стек |
| :--- | :--- | :--- |
| [UNIFIED_SWARM_AUTONOMY_GEMINI_GUIDE.md](UNIFIED_SWARM_AUTONOMY_GEMINI_GUIDE.md) | Единая архитектура автономного роя БПЛА (HFSM) | `CBBA` + `WildNav (SuperPoint/LightGlue)` + `OptFlow/IMU EKF3` + `OA` + `YOLOv7-tiny RKNN` + `LightTrack/PN`, `ArduCopter 4.7.2`, `RK3588` & `RK3576` |
| [LIGHTTRACK_PN_RKNN_GEMINI_GUIDE.md](LIGHTTRACK_PN_RKNN_GEMINI_GUIDE.md) | Бортовой комплекс визуального захвата и пропорционального наведения | `LightTrack INT8 RKNN`, `RGA` (ноль OpenCV), `ContinuousEKF`, `True PN`, `FOV Pitch Guard`, `Khadas RK3588` & `RK3576 C++17` |
| [OBSTACLE_AVOIDANCE_GEMINI_GUIDE.md](OBSTACLE_AVOIDANCE_GEMINI_GUIDE.md) | Автономный 3D-облёт препятствий в городской среде | `OctoMap`, `OMPL Informed RRT*`, `4× dToF VB22A/VB10A`, `Front-Cam TTC`, `Minimum Snap (PVA/VEL/HOLD)`, `ROS 2 Humble + ArduCopter` |
| [ARDUPILOT_PID_SYSID_GEMINI_GUIDE.md](ARDUPILOT_PID_SYSID_GEMINI_GUIDE.md) | Расчёт, настройка и частотная валидация PID-регуляторов | `ArduCopter 4.7.2`, `SystemID`, `Welch FRF`, `CIFER`, синтез `AC_PID` по Боде, `INS_HNTCH`, эталон `QUAD_X_615_SIYI_N7` |

## Связанный репозиторий кода
- https://github.com/Tairzhan123/lighttrack-pn-rknn (ветка `main`)
