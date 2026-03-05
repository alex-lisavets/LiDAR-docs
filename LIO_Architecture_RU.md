# Архитектура LiDAR-Inertial Odometry (LIO) для Q3D SDK

## Содержание

1. [Обзор проблемы](#1-обзор-проблемы)
2. [Общая архитектура LIO](#2-общая-архитектура-lio)
3. [Ключевые компоненты](#3-ключевые-компоненты)
4. [Референсные системы](#4-референсные-системы)
5. [HDMapping — оффлайн-оптимизация](#5-hdmapping--оффлайн-оптимизация)
6. [План интеграции с Q3D SDK](#6-план-интеграции-с-q3d-sdk)
7. [Пример кода](#7-пример-кода)

---

## 1. Обзор проблемы

При перемещении LiDAR по **6 степеням свободы** (3 трансляции + 3 ротации) возникает **motion distortion** — искажение облака точек внутри одного скана. Точки, измеренные в начале скана, и точки, измеренные в конце, принадлежат **разным позам** сенсора.

```
    Поза в момент t₀              Поза в момент t₁
    (начало скана)                (конец скана)
         ┌───┐                        ┌───┐
         │ L │  ───── движение ─────► │ L │
         └───┘                        └───┘
           │                            │
           ▼                            ▼
      Точки A,B,C                 Точки X,Y,Z
      (СК позы t₀)               (СК позы t₁)

    Без коррекции: все точки A..Z помещаются           
    в одну СК → геометрия искажена!                    
```

### Что уже есть в SDK

| Возможность SDK | Зачем нужна для LIO |
|:---|:---|
| `q3d::IMU` — акселерометр + гироскоп | Предсказание позы между LiDAR-фреймами |
| `sequenceID` — синхронизация IMU и LiDAR | Точное сопоставление данных двух сенсоров |
| `perPointTs` — таймстемп каждой точки | **Motion compensation** (deskew) внутри скана |
| `Eigen` + `Open3D` | Геометрические вычисления и ICP-регистрация |
| `SceneContext` с `pose` и `map` | Готовая структура для хранения позы и карты |

---

## 2. Общая архитектура LIO

### Высокоуровневый конвейер

```
 ╔════════════════════╗         ╔══════════════════════════╗
 ║   IMU (100-400 Hz) ║         ║   LiDAR (10-30 Hz)       ║
 ╚════════╤═══════════╝         ╚════════════╤═════════════╝
          │                                  │
          ▼                                  ▼
 ┌────────────────────┐          ┌───────────────────────────┐
 │  IMU Preintegration │          │  Motion Compensation     │
 │  (накопление ΔR,   │─────────►│  (Deskew / Undistort)     │
 │   Δv, Δp)          │  поза    │  per-point коррекция      │
 └────────┬───────────┘          └─────────────┬─────────────┘
          │                                    │
          │         ┌──────────────────────┐   │
          └────────►│  State Estimation    │◄──┘
                    │  (IEKF)              │
                    │                      │
                    │  x = [R, p, v,       │
                    │       bg, ba, g]     │
                    │                      │
                    │  predict: IMU prop.  │
                    │  update: scan match  │
                    └──────────┬───────────┘
                               │
                               ▼
                    ┌──────────────────────┐
                    │   Map Management     │
                    │   (ikd-Tree /        │
                    │    VoxelMap)         │
                    └──────────────────────┘
```

### Поток данных по временной шкале

```
Время ──────────────────────────────────────────────────────────►

IMU:    ·  ·  ·  ·  ·  ·  ·  ·  ·  ·  ·  ·  ·  ·  ·  ·  ·  ·
        ▲  ▲  ▲  ▲  ▲  ▲  ▲  ▲  ▲  ▲  ▲  ▲  ▲  ▲  ▲  ▲  ▲  ▲
        │  │  │  │  │  │  │  │  │  │  │  │  │  │  │  │  │  │
LiDAR:  ├──────────────────┤  ├──────────────────┤  ├─────────
             Фрейм k               Фрейм k+1        Фрейм k+2

        ◄──── preintegration ────►
              между фреймами

        Точки внутри фрейма имеют
        индивидуальные timestamps (perPointTs)
```

---

## 3. Ключевые компоненты

### 3.1. IMU Preintegration

Между двумя последовательными LiDAR-фреймами приходит множество IMU-замеров. **Preintegration** (Forster et al., 2017) накапливает их в компактную форму:

```
Входные данные:
  IMU замеры: { (aₘ, ωₘ, t) }  между tₖ и tₖ₊₁

Вычисляется:
  ΔRₖₖ₊₁  — относительная ротация
  Δvₖₖ₊₁  — относительная скорость
  Δpₖₖ₊₁  — относительная позиция
```

**Модель IMU-измерений:**

$$\tilde{\omega} = \omega + b_g + n_g$$
$$\tilde{a} = R^T(a - g) + b_a + n_a$$

где $b_g$, $b_a$ — biases гироскопа и акселерометра, $n_g$, $n_a$ — шумы.

**Уравнения preintegration:**

$$\Delta R_{ij} = \prod_{k=i}^{j-1} \text{Exp}((\tilde{\omega}_k - b_g) \cdot \Delta t)$$

$$\Delta v_{ij} = \sum_{k=i}^{j-1} \Delta R_{ik} \cdot (\tilde{a}_k - b_a) \cdot \Delta t$$

$$\Delta p_{ij} = \sum_{k=i}^{j-1} \left[ \Delta v_{ik} \cdot \Delta t + \frac{1}{2} \Delta R_{ik} \cdot (\tilde{a}_k - b_a) \cdot \Delta t^2 \right]$$

---

### 3.2. Motion Compensation (Deskew)

**Цель:** привести все точки скана в единую систему координат (обычно — конец скана).

**Алгоритм:**

```
Вход:
  - Облако точек: {p₁, p₂, ..., pₙ}
  - Timestamps:   {t₁, t₂, ..., tₙ}   (из perPointTs)
  - Поза начала скана:  T_start
  - Поза конца скана:   T_end

Для каждой точки pᵢ:
  1. Вычислить коэффициент:  s = (tᵢ - t_start) / (t_end - t_start)
  2. Интерполировать позу:   T(s) = SLERP(R_start, R_end, s)
                                    + LERP(t_start, t_end, s)
  3. Трансформировать:       p'ᵢ = T_end⁻¹ · T(s) · pᵢ

Выход: скорректированное облако {p'₁, p'₂, ..., p'ₙ}
```

**Визуализация эффекта Deskew:**

```
  До коррекции (motion distortion):     После коррекции (deskewed):

      ╱ ╲                                     │     │
     ╱   ╲       ← стена                      │     │    ← стена ровная
    ╱     ╲          изогнута                 │     │
   ╱       ╲                                  │     │
```

---

### 3.3. Scan-to-Map Matching

После deskew нужно зарегистрировать текущий скан относительно глобальной карты.

| Метод | Описание | Плюсы | Минусы |
|:------|:---------|:------|:-------|
| **Point-to-Point ICP** | Минимизация расстояний между ближайшими точками | Простая реализация | Медленная сходимость |
| **Point-to-Plane ICP** | Минимизация расстояний до плоскостей | Быстрая сходимость, точен | Требует нормали |
| **LOAM Features** | Извлечение edge/planar features, matching по ним | Быстро, робастно | Сложнее в реализации |
| **NDT** | Normal Distribution Transform | Не требует соответствий | Зависит от разрешения сетки |
| **Generalized ICP** | Плоскость-к-плоскости | Очень точен | Вычислительно затратен |

**Рекомендация:** начать с **Point-to-Plane ICP** (доступен в Open3D), перейти на feature-based matching для real-time.

---

### 3.4. State Estimation — IEKF

**Iterated Extended Kalman Filter** — стандарт де-факто в современных LIO:

```
Вектор состояния:

  x = [ R  |  p  |  v  |  bg  |  ba  |  g ]
        ↑     ↑     ↑     ↑      ↑      ↑
      ротация позиция скорость bias   bias  гравитация
      (SO3)  (R³)    (R³)   гиро  аксел  (R³)
                            (R³)  (R³)

Размерность: 3+3+3+3+3+3 = 18 (на manifold SO(3)×R¹⁵)
```

**Цикл работы IEKF:**

```
┌─────────────────────────────────────────────────┐
│                                                 │
│  1. PREDICT (каждый IMU замер):                 │
│     R ← R · Exp((ω - bg) · Δt)                  │
│     v ← v + R·(a - ba)·Δt + g·Δt                │
│     p ← p + v·Δt + ½·R·(a - ba)·Δt²             │
│     P ← F·P·Fᵀ + Q     (ковариация)             │
│                                                 │
│  2. UPDATE (каждый LiDAR фрейм):                │
│     for iter = 1..N:     (итерации)             │
│       Найти соответствия в карте                │
│       Вычислить residuals: rᵢ = nᵢᵀ(pᵢ - qᵢ)    │
│       Вычислить Jacobian H                      │
│       K = P·Hᵀ·(H·P·Hᵀ + R)⁻¹                   │
│       x ← x ⊕ K·r       (обновление на SO(3))  │
│       P ← (I - K·H)·P                           │
│                                                 │
│  3. MAP UPDATE:                                 │
│     Вставить deskewed скан в карту              │
│                                                 │
└─────────────────────────────────────────────────┘
```

---

### 3.5. Map Management

Эффективное хранение карты — критический компонент для real-time:

| Структура | Операции | Сложность | Используется в |
|:----------|:---------|:----------|:---------------|
| **ikd-Tree** | Insert, Delete, KNN, Box-search | O(log n) | FAST-LIO2 |
| **VoxelMap** | Hash lookup, plane fitting | O(1) amortized | Faster-LIO, VoxelMap |
| **Octree** | Hierarchical spatial partitioning | O(log n) | Общее применение |
| **nanoflann KD-Tree** | KNN, Radius search | O(log n) build | Уже есть в SDK! |

**Рекомендация:** начать с вашего `nanoflann` (уже в `examples/nanoflann.hpp`), потом перейти на **ikd-Tree** или **VoxelMap** для incremental updates.

**Структура VoxelMap:**

```
Глобальное пространство разбивается на воксели:

┌─────┬─────┬─────┬─────┐
│  ·  │  ·  │     │     │
│· · ·│ · · │     │     │   Каждый воксель хранит:
│  ·  │  ·  │     │  ·  │   - Точки (до N штук)
├─────┼─────┼─────┼─────┤   - Параметры плоскости (n, d)
│     │· · ·│· · ·│     │   - Ковариационную матрицу
│     │· · ·│· · ·│     │
│     │· · ·│  ·  │     │   Поиск: hash(voxel_key) → O(1)
├─────┼─────┼─────┼─────┤
│     │     │· · ·│  ·  │
│  ·  │     │  ·  │· · ·│
│     │     │     │  ·  │
└─────┴─────┴─────┴─────┘
```

---

## 4. Референсные системы

### Сравнительная таблица

| Система | Фильтр | Карта | Loop Closure | Скорость | Точность | Зависимости |
|:--------|:-------|:------|:-------------|:---------|:---------|:------------|
| **FAST-LIO2** | IEKF | ikd-Tree | ❌ | ⭐⭐⭐⭐⭐ | ⭐⭐⭐⭐ | Eigen, ikd-Tree |
| **LIO-SAM** | Factor Graph | — | ✅ (GPS+Scan) | ⭐⭐⭐ | ⭐⭐⭐⭐⭐ | GTSAM, PCL |
| **POINT-LIO** | IEKF | ikd-Tree | ❌ | ⭐⭐⭐⭐⭐ | ⭐⭐⭐⭐ | Eigen, ikd-Tree |
| **Faster-LIO** | IEKF | iVox | ❌ | ⭐⭐⭐⭐⭐+ | ⭐⭐⭐⭐ | Eigen |
| **KISS-ICP** | — (только ICP) | VoxelMap | ❌ | ⭐⭐⭐⭐ | ⭐⭐⭐ | Eigen |
| **HDMapping** | Pose Graph | — | ✅ (multi-session) | Оффлайн | ⭐⭐⭐⭐⭐ | Eigen, GTSAM |

### Рекомендация по выбору

```
                    Нужно real-time?
                    /              \
                  Да               Нет
                  │                 │
          Aggressive motion?    ► HDMapping
              /        \          (post-processing)
            Да          Нет
             │           │
         POINT-LIO   FAST-LIO2
                         │
                    Нужен loop closure?
                    /              \
                  Да               Нет
                   │                │
               LIO-SAM         FAST-LIO2
                                (достаточно)
```

---

## 5. HDMapping — оффлайн-оптимизация

[HDMapping](https://github.com/MapsHD/HDMapping) — полноценная система для **пост-обработки** и **глобальной оптимизации** карт.

### Роль HDMapping в пайплайне

```
┌──────────────────────────────────────────────────────────────────┐
│                          REAL-TIME                               │
│                                                                  │
│   LiDAR + IMU ──► LIO Odometry ──► Траектория + сканы            │
│                                     (с накопленным drift)        │
└───────────────────────────┬──────────────────────────────────────┘
                            │
                            ▼  Сохранение на диск
┌──────────────────────────────────────────────────────────────────┐
│                        POST-PROCESSING                           │
│                                                                  │
│   HDMapping:                                                     │
│     1. Загрузка траектории + сканов                              │
│     2. Loop closure detection (ICP-based)                        │
│     3. Pose graph optimization                                   │
│     4. Multi-session alignment                                   │
│     5. Экспорт оптимизированной карты                            │
│                                                                  │
│   Результат: глобально-консистентная карта без drift             │
└──────────────────────────────────────────────────────────────────┘
```

### Когда использовать HDMapping

| Сценарий | Рекомендация |
|:---------|:-------------|
| Построение карты помещения / здания | ✅ LIO → HDMapping |
| Повторное картирование одной зоны | ✅ Multi-session merge |
| Real-time навигация / SLAM | ❌ Только LIO |
| Контроль качества карты | ✅ Визуализация + метрики |

---

## 6. План интеграции с Q3D SDK

### Фаза 1 — Motion Compensation (Deskew)

> **Цель:** устранить motion distortion внутри одного скана.
> **Сложность:** низкая. **Результат:** заметное улучшение качества отдельных фреймов.

```
Что использовать из SDK:
  ✓ q3d::IMU (accel, gyro, timestamp, sequenceID)
  ✓ perPointTs — per-point timestamps
  ✓ IMU callback → буферизация по sequenceID

Что добавить:
  + Интерполяция ротации (SLERP) между IMU-замерами
  + Трансформация каждой точки по её timestamp
```

### Фаза 2 — LIO Odometry

> **Цель:** оценка 6DoF позы в реальном времени.
> **Сложность:** средняя. **Результат:** непрерывная траектория + карта окружения.

```
Что использовать из SDK:
  ✓ Eigen — все алгебраические операции
  ✓ Open3D RegistrationICP — scan matching
  ✓ nanoflann — поиск ближайших соседей
  ✓ SceneContext (pose, map) — хранение состояния

Что добавить:
  + IMU Preintegrator
  + IEKF (Iterated Extended Kalman Filter)
  + VoxelMap или ikd-Tree для incremental map
```

### Фаза 3 — Глобальная оптимизация

> **Цель:** устранение drift и замыкание петель.
> **Сложность:** высокая. **Результат:** глобально-консистентная карта.

```
Что добавить:
  + Loop closure detector (Scan Context / ICP score)
  + Pose graph optimizer (GTSAM / g2o / HDMapping)
  + Пересчёт карты по оптимизированным позам
```

### Диаграмма модулей

```
modules/
  ├── device/              ← существует (LiDAR интерфейс)
  ├── mapper/              ← существует (визуализация облака)
  ├── visualizer/          ← существует (Open3D визуализация)
  │
  ├── odometry/            ← НОВЫЙ МОДУЛЬ
  │   ├── imu_preintegrator.h/.cpp
  │   ├── iekf.h/.cpp
  │   ├── deskew.h/.cpp
  │   └── lio.h/.cpp       (главный класс LidarInertialOdometry)
  │
  └── mapping/             ← НОВЫЙ МОДУЛЬ
      ├── voxel_map.h/.cpp
      ├── loop_closure.h/.cpp
      └── pose_graph.h/.cpp
```

---

## 7. Пример кода

### Интерфейс модуля LIO

```cpp
#pragma once

#include "device/base_config.h"
#include "utilities/common.h"
#include <Eigen/Dense>
#include <deque>
#include <vector>

namespace q3d {

class LidarInertialOdometry {
public:
    struct Config {
        // IMU параметры
        double imu_accel_noise    = 0.1;      // м/с²/√Гц
        double imu_gyro_noise     = 0.01;     // рад/с/√Гц
        double imu_accel_bias_rw  = 0.002;    // random walk
        double imu_gyro_bias_rw   = 0.0002;

        // LiDAR параметры
        double scan_match_thresh  = 0.5;      // метры
        int    iekf_max_iters     = 4;

        // Карта
        double voxel_size         = 0.5;      // метры
        int    max_points_per_vox = 20;
    };

    LidarInertialOdometry(const Config& cfg = Config());
    ~LidarInertialOdometry() = default;

    /// Принимает IMU данные (вызывается из callback, thread-safe)
    void feedIMU(const q3d::IMU& imu);

    /// Принимает LiDAR скан и возвращает deskewed облако + позу
    bool feedScan(const q3d::fvec& points,
                  const q3d::i64vec& timestamps,
                  uint64_t sequenceID);

    /// Текущая оценка позы (4×4 матрица трансформации)
    Eigen::Matrix4d getCurrentPose() const;

    /// Последнее скорректированное облако
    std::vector<Eigen::Vector3d> getDeskewedCloud() const;

    /// Сброс состояния
    void reset();

private:
    void propagateIMU(const q3d::IMU& imu);
    void deskewScan(const q3d::fvec& points, const q3d::i64vec& ts);
    void updateWithScan();

    Config                      config_;
    std::deque<q3d::IMU>        imu_buffer_;
    std::mutex                  imu_mutex_;
    Eigen::Matrix4d             current_pose_;
    Eigen::Vector3d             velocity_;
    Eigen::Vector3d             gravity_;
    Eigen::Vector3d             bias_gyro_;
    Eigen::Vector3d             bias_accel_;
    std::vector<Eigen::Vector3d> deskewed_cloud_;
    bool                        initialized_ = false;
};

} // namespace q3d
```

### Основной цикл приложения

```cpp
#include "device/factory.hpp"
#include "odometry/lio.h"
#include "mapper/mapper.h"
#include "visualizer/sceneViewer.h"

int main() {
    auto lidar = q3d::factory::create();

    // ... (настройка устройства) ...

    q3d::LidarInertialOdometry lio;

    // 1. IMU данные → LIO
    lidar->installIMUCallback([&](const q3d::IMU& imu) {
        lio.feedIMU(imu);
    });

    // 2. Визуализация
    SceneContext sceneCntx;
    sceneCntx.map = std::make_shared<CloudOD>();
    sceneCntx.pose = Eigen::Matrix4d::Identity();

    lidar->startCapture();
    std::vector<float> pointCloud;
    std::vector<int64_t> timestamps;
    uint64_t sequenceID = 0;

    while (true) {
        if (!lidar->pullNextFrame(pointCloud, timestamps, sequenceID, -1))
            continue;

        // 3. Подать скан в LIO → deskew + оценка позы
        lio.feedScan(pointCloud, timestamps, sequenceID);

        Eigen::Matrix4d pose = lio.getCurrentPose();
        auto deskewed = lio.getDeskewedCloud();

        // 4. Трансформация в мировую СК
        auto worldCloud = std::make_shared<CloudOD>();
        Eigen::Matrix3d R = pose.block<3,3>(0,0);
        Eigen::Vector3d t = pose.block<3,1>(0,3);

        for (const auto& pt : deskewed)
            worldCloud->points_.push_back(R * pt + t);

        // 5. Обновление карты
        *sceneCntx.map += *worldCloud;

        // 6. Визуализация / дальнейшая обработка...
    }

    lidar->stopCapture();
    return 0;
}
```

---

## Приложение: Полезные ссылки

| Ресурс | Описание |
|:-------|:---------|
| [FAST-LIO2](https://github.com/hku-mars/FAST_LIO) | Tightly-coupled LIO с ikd-Tree |
| [LIO-SAM](https://github.com/TixiaoShan/LIO-SAM) | Factor graph LIO с loop closure |
| [POINT-LIO](https://github.com/hku-mars/Point-LIO) | LIO на уровне отдельных точек |
| [Faster-LIO](https://github.com/gaoxiang12/faster-lio) | Ускоренная версия с iVox |
| [KISS-ICP](https://github.com/PRBonn/kiss-icp) | Минималистичная LiDAR-одометрия |
| [HDMapping](https://github.com/MapsHD/HDMapping) | Пост-обработка и оптимизация карт |
| [ikd-Tree](https://github.com/hku-mars/ikd-Tree) | Incremental KD-дерево |
| Forster et al. «IMU Preintegration on Manifold» | Математическая основа preintegration |
