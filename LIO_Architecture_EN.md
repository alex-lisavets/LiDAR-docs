# LiDAR-Inertial Odometry (LIO) Architecture for Q3D SDK

## Table of Contents

1. [Problem Overview](#1-problem-overview)
2. [LIO Architecture Overview](#2-lio-architecture-overview)
3. [Key Components](#3-key-components)
4. [Reference Systems](#4-reference-systems)
5. [HDMapping — Offline Optimization](#5-hdmapping--offline-optimization)
6. [Integration Plan with Q3D SDK](#6-integration-plan-with-q3d-sdk)
7. [Code Example](#7-code-example)

---

## 1. Problem Overview

When a LiDAR moves with **6 degrees of freedom** (3 translations + 3 rotations), **motion distortion** occurs — the point cloud within a single scan gets distorted. Points measured at the beginning of the scan and at the end belong to **different sensor poses**.

```
    Pose at time t₀                Pose at time t₁
    (scan start)                   (scan end)
         ┌───┐                        ┌───┐
         │ L │  ────── motion ──────► │ L │
         └───┘                        └───┘
           │                            │
           ▼                            ▼
      Points A,B,C                Points X,Y,Z
      (frame of t₀)              (frame of t₁)

    Without correction: all points A..Z are placed
    in the same frame → geometry is distorted!
```

### What the SDK Already Provides

| SDK Capability | LIO Purpose |
|:---|:---|
| `q3d::IMU` — accelerometer + gyroscope | Pose prediction between LiDAR frames |
| `sequenceID` — IMU-LiDAR synchronization | Precise matching of both sensor data streams |
| `perPointTs` — per-point timestamps | **Motion compensation** (deskew) within a scan |
| `Eigen` + `Open3D` | Geometric computations and ICP registration |
| `SceneContext` with `pose` and `map` | Ready-made structure for pose and map storage |

---

## 2. LIO Architecture Overview

### High-Level Pipeline

```
 ╔════════════════════╗         ╔══════════════════════════╗
 ║  IMU (100-400 Hz)  ║         ║   LiDAR (10-30 Hz)       ║
 ╚════════╤═══════════╝         ╚════════════╤═════════════╝
          │                                  │
          ▼                                  ▼
 ┌────────────────────┐          ┌───────────────────────────┐
 │ IMU Preintegration │          │  Motion Compensation      │
 │  (accumulate ΔR,   │─────────►│  (Deskew / Undistort)     │
 │   Δv, Δp)          │  pose    │  per-point correction     │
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

### Data Flow Timeline

```
Time ──────────────────────────────────────────────────────────►

IMU:    ·  ·  ·  ·  ·  ·  ·  ·  ·  ·  ·  ·  ·  ·  ·  ·  ·  ·
        ▲  ▲  ▲  ▲  ▲  ▲  ▲  ▲  ▲  ▲  ▲  ▲  ▲  ▲  ▲  ▲  ▲  ▲
        │  │  │  │  │  │  │  │  │  │  │  │  │  │  │  │  │  │
LiDAR:  ├──────────────────┤  ├──────────────────┤  ├─────────
             Frame k                Frame k+1         Frame k+2

        ◄── preintegration ────►
            between frames

        Points within a frame have
        individual timestamps (perPointTs)
```

---

## 3. Key Components

### 3.1. IMU Preintegration

Between two consecutive LiDAR frames, many IMU measurements arrive. **Preintegration** (Forster et al., 2017) accumulates them into a compact form:

```
Input:
  IMU measurements: { (aₘ, ωₘ, t) }  between tₖ and tₖ₊₁

Computed:
  ΔRₖₖ₊₁  — relative rotation
  Δvₖₖ₊₁  — relative velocity
  Δpₖₖ₊₁  — relative position
```

**IMU measurement model:**

$$\tilde{\omega} = \omega + b_g + n_g$$
$$\tilde{a} = R^T(a - g) + b_a + n_a$$

where $b_g$, $b_a$ are gyroscope and accelerometer biases, $n_g$, $n_a$ are noise terms.

**Preintegration equations:**

$$\Delta R_{ij} = \prod_{k=i}^{j-1} \text{Exp}((\tilde{\omega}_k - b_g) \cdot \Delta t)$$

$$\Delta v_{ij} = \sum_{k=i}^{j-1} \Delta R_{ik} \cdot (\tilde{a}_k - b_a) \cdot \Delta t$$

$$\Delta p_{ij} = \sum_{k=i}^{j-1} \left[ \Delta v_{ik} \cdot \Delta t + \frac{1}{2} \Delta R_{ik} \cdot (\tilde{a}_k - b_a) \cdot \Delta t^2 \right]$$

---

### 3.2. Motion Compensation (Deskew)

**Goal:** Transform all scan points into a single coordinate frame (typically the scan end).

**Algorithm:**

```
Input:
  - Point cloud: {p₁, p₂, ..., pₙ}
  - Timestamps:  {t₁, t₂, ..., tₙ}   (from perPointTs)
  - Scan start pose:  T_start
  - Scan end pose:    T_end

For each point pᵢ:
  1. Compute ratio:      s = (tᵢ - t_start) / (t_end - t_start)
  2. Interpolate pose:   T(s) = SLERP(R_start, R_end, s)
                                + LERP(t_start, t_end, s)
  3. Transform:          p'ᵢ = T_end⁻¹ · T(s) · pᵢ

Output: corrected cloud {p'₁, p'₂, ..., p'ₙ}
```

**Deskew Effect Visualization:**

```
  Before correction (motion distortion):   After correction (deskewed):

      ╱ ╲                                    │     │
     ╱   ╲       ← wall appears              │     │    ← wall is straight
    ╱     ╲          curved                  │     │
   ╱       ╲                                 │     │
```

---

### 3.3. Scan-to-Map Matching

After deskewing, the current scan must be registered against the global map.

| Method | Description | Pros | Cons |
|:-------|:-----------|:-----|:-----|
| **Point-to-Point ICP** | Minimize distances between closest points | Simple implementation | Slow convergence |
| **Point-to-Plane ICP** | Minimize distances to planes | Fast convergence, accurate | Requires normals |
| **LOAM Features** | Extract edge/planar features, match them | Fast, robust | More complex to implement |
| **NDT** | Normal Distribution Transform | No correspondences needed | Depends on grid resolution |
| **Generalized ICP** | Plane-to-plane | Very accurate | Computationally expensive |

**Recommendation:** Start with **Point-to-Plane ICP** (available in Open3D), then move to feature-based matching for real-time performance.

---

### 3.4. State Estimation — IEKF

**Iterated Extended Kalman Filter** — the de facto standard in modern LIO systems:

```
State vector:

  x = [ R  |  p  |  v  |  bg  |  ba  |  g ]
        ↑     ↑     ↑     ↑      ↑      ↑
     rotation pos. velocity bias   bias  gravity
      (SO3)  (R³)    (R³)  gyro  accel   (R³)
                            (R³)  (R³)

Dimensionality: 3+3+3+3+3+3 = 18 (on manifold SO(3)×R¹⁵)
```

**IEKF Operation Cycle:**

```
┌─────────────────────────────────────────────────┐
│                                                 │
│  1. PREDICT (every IMU measurement):            │
│     R ← R · Exp((ω - bg) · Δt)                  │
│     v ← v + R·(a - ba)·Δt + g·Δt                │
│     p ← p + v·Δt + ½·R·(a - ba)·Δt²             │
│     P ← F·P·Fᵀ + Q     (covariance)             │
│                                                 │
│  2. UPDATE (every LiDAR frame):                 │
│     for iter = 1..N:     (iterations)           │
│       Find correspondences in map               │
│       Compute residuals: rᵢ = nᵢᵀ(pᵢ - qᵢ)      │
│       Compute Jacobian H                        │
│       K = P·Hᵀ·(H·P·Hᵀ + R)⁻¹                   │
│       x ← x ⊕ K·r       (update on SO(3))      │
│       P ← (I - K·H)·P                           │
│                                                 │
│  3. MAP UPDATE:                                 │
│     Insert deskewed scan into map               │
│                                                 │
└─────────────────────────────────────────────────┘
```

---

### 3.5. Map Management

Efficient map storage is a critical component for real-time performance:

| Structure | Operations | Complexity | Used In |
|:----------|:----------|:-----------|:--------|
| **ikd-Tree** | Insert, Delete, KNN, Box-search | O(log n) | FAST-LIO2 |
| **VoxelMap** | Hash lookup, plane fitting | O(1) amortized | Faster-LIO, VoxelMap |
| **Octree** | Hierarchical spatial partitioning | O(log n) | General purpose |
| **nanoflann KD-Tree** | KNN, Radius search | O(log n) build | Already in SDK! |

**Recommendation:** Start with your existing `nanoflann` (already in `examples/nanoflann.hpp`), then transition to **ikd-Tree** or **VoxelMap** for incremental updates.

**VoxelMap Structure:**

```
Global space is divided into voxels:

┌─────┬─────┬─────┬─────┐
│  ·  │  ·  │     │     │
│· · ·│ · · │     │     │   Each voxel stores:
│  ·  │  ·  │     │  ·  │   - Points (up to N)
├─────┼─────┼─────┼─────┤   - Plane parameters (n, d)
│     │· · ·│· · ·│     │   - Covariance matrix
│     │· · ·│· · ·│     │
│     │· · ·│  ·  │     │   Lookup: hash(voxel_key) → O(1)
├─────┼─────┼─────┼─────┤
│     │     │· · ·│  ·  │
│  ·  │     │  ·  │· · ·│
│     │     │     │  ·  │
└─────┴─────┴─────┴─────┘
```

---

## 4. Reference Systems

### Comparison Table

| System | Filter | Map | Loop Closure | Speed | Accuracy | Dependencies |
|:-------|:-------|:----|:-------------|:------|:---------|:-------------|
| **FAST-LIO2** | IEKF | ikd-Tree | ❌ | ⭐⭐⭐⭐⭐ | ⭐⭐⭐⭐ | Eigen, ikd-Tree |
| **LIO-SAM** | Factor Graph | — | ✅ (GPS+Scan) | ⭐⭐⭐ | ⭐⭐⭐⭐⭐ | GTSAM, PCL |
| **POINT-LIO** | IEKF | ikd-Tree | ❌ | ⭐⭐⭐⭐⭐ | ⭐⭐⭐⭐ | Eigen, ikd-Tree |
| **Faster-LIO** | IEKF | iVox | ❌ | ⭐⭐⭐⭐⭐+ | ⭐⭐⭐⭐ | Eigen |
| **KISS-ICP** | — (ICP only) | VoxelMap | ❌ | ⭐⭐⭐⭐ | ⭐⭐⭐ | Eigen |
| **HDMapping** | Pose Graph | — | ✅ (multi-session) | Offline | ⭐⭐⭐⭐⭐ | Eigen, GTSAM |

### Decision Flowchart

```
                    Need real-time?
                    /              \
                  Yes              No
                  │                 │
          Aggressive motion?    ► HDMapping
              /        \          (post-processing)
            Yes         No
             │           │
         POINT-LIO   FAST-LIO2
                         │
                    Need loop closure?
                    /              \
                  Yes              No
                   │                │
               LIO-SAM         FAST-LIO2
                                (sufficient)
```

---

## 5. HDMapping — Offline Optimization

[HDMapping](https://github.com/MapsHD/HDMapping) is a complete system for **post-processing** and **global map optimization**.

### HDMapping's Role in the Pipeline

```
┌──────────────────────────────────────────────────────────────────┐
│                          REAL-TIME                               │
│                                                                  │
│   LiDAR + IMU ──► LIO Odometry ──► Trajectory + scans            │
│                                     (with accumulated drift)     │
└───────────────────────────┬──────────────────────────────────────┘
                            │
                            ▼  Save to disk
┌──────────────────────────────────────────────────────────────────┐
│                        POST-PROCESSING                           │
│                                                                  │
│   HDMapping:                                                     │
│     1. Load trajectory + scans                                   │
│     2. Loop closure detection (ICP-based)                        │
│     3. Pose graph optimization                                   │
│     4. Multi-session alignment                                   │
│     5. Export optimized map                                      │
│                                                                  │
│   Result: globally-consistent map without drift                  │
└──────────────────────────────────────────────────────────────────┘
```

### When to Use HDMapping

| Scenario | Recommendation |
|:---------|:--------------|
| Building a room / building map | ✅ LIO → HDMapping |
| Repeated mapping of the same area | ✅ Multi-session merge |
| Real-time navigation / SLAM | ❌ LIO only |
| Map quality control | ✅ Visualization + metrics |

---

## 6. Integration Plan with Q3D SDK

### Phase 1 — Motion Compensation (Deskew)

> **Goal:** Eliminate motion distortion within a single scan.
> **Complexity:** Low. **Outcome:** Noticeable improvement in individual frame quality.

```
What to use from the SDK:
  ✓ q3d::IMU (accel, gyro, timestamp, sequenceID)
  ✓ perPointTs — per-point timestamps
  ✓ IMU callback → buffering by sequenceID

What to add:
  + Rotation interpolation (SLERP) between IMU measurements
  + Per-point transformation based on timestamp
```

### Phase 2 — LIO Odometry

> **Goal:** Real-time 6DoF pose estimation.
> **Complexity:** Medium. **Outcome:** Continuous trajectory + environment map.

```
What to use from the SDK:
  ✓ Eigen — all algebraic operations
  ✓ Open3D RegistrationICP — scan matching
  ✓ nanoflann — nearest neighbor search
  ✓ SceneContext (pose, map) — state storage

What to add:
  + IMU Preintegrator
  + IEKF (Iterated Extended Kalman Filter)
  + VoxelMap or ikd-Tree for incremental map
```

### Phase 3 — Global Optimization

> **Goal:** Eliminate drift and close loops.
> **Complexity:** High. **Outcome:** Globally-consistent map.

```
What to add:
  + Loop closure detector (Scan Context / ICP score)
  + Pose graph optimizer (GTSAM / g2o / HDMapping)
  + Map recomputation with optimized poses
```

### Module Diagram

```
modules/
  ├── device/              ← exists (LiDAR interface)
  ├── mapper/              ← exists (point cloud visualization)
  ├── visualizer/          ← exists (Open3D visualization)
  │
  ├── odometry/            ← NEW MODULE
  │   ├── imu_preintegrator.h/.cpp
  │   ├── iekf.h/.cpp
  │   ├── deskew.h/.cpp
  │   └── lio.h/.cpp       (main LidarInertialOdometry class)
  │
  └── mapping/             ← NEW MODULE
      ├── voxel_map.h/.cpp
      ├── loop_closure.h/.cpp
      └── pose_graph.h/.cpp
```

---

## 7. Code Example

### LIO Module Interface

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
        // IMU parameters
        double imu_accel_noise    = 0.1;      // m/s²/√Hz
        double imu_gyro_noise     = 0.01;     // rad/s/√Hz
        double imu_accel_bias_rw  = 0.002;    // random walk
        double imu_gyro_bias_rw   = 0.0002;

        // LiDAR parameters
        double scan_match_thresh  = 0.5;      // meters
        int    iekf_max_iters     = 4;

        // Map
        double voxel_size         = 0.5;      // meters
        int    max_points_per_vox = 20;
    };

    LidarInertialOdometry(const Config& cfg = Config());
    ~LidarInertialOdometry() = default;

    /// Feed IMU data (called from callback, thread-safe)
    void feedIMU(const q3d::IMU& imu);

    /// Feed a LiDAR scan and compute deskewed cloud + pose
    bool feedScan(const q3d::fvec& points,
                  const q3d::i64vec& timestamps,
                  uint64_t sequenceID);

    /// Current estimated pose (4×4 transformation matrix)
    Eigen::Matrix4d getCurrentPose() const;

    /// Last deskewed point cloud
    std::vector<Eigen::Vector3d> getDeskewedCloud() const;

    /// Reset state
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

### Main Application Loop

```cpp
#include "device/factory.hpp"
#include "odometry/lio.h"
#include "mapper/mapper.h"
#include "visualizer/sceneViewer.h"

int main() {
    auto lidar = q3d::factory::create();

    // ... (device setup) ...

    q3d::LidarInertialOdometry lio;

    // 1. Feed IMU data → LIO
    lidar->installIMUCallback([&](const q3d::IMU& imu) {
        lio.feedIMU(imu);
    });

    // 2. Visualization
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

        // 3. Feed scan to LIO → deskew + pose estimation
        lio.feedScan(pointCloud, timestamps, sequenceID);

        Eigen::Matrix4d pose = lio.getCurrentPose();
        auto deskewed = lio.getDeskewedCloud();

        // 4. Transform to world frame
        auto worldCloud = std::make_shared<CloudOD>();
        Eigen::Matrix3d R = pose.block<3,3>(0,0);
        Eigen::Vector3d t = pose.block<3,1>(0,3);

        for (const auto& pt : deskewed)
            worldCloud->points_.push_back(R * pt + t);

        // 5. Update map
        *sceneCntx.map += *worldCloud;

        // 6. Visualization / further processing...
    }

    lidar->stopCapture();
    return 0;
}
```

---

## Appendix: Useful Links

| Resource | Description |
|:---------|:-----------|
| [FAST-LIO2](https://github.com/hku-mars/FAST_LIO) | Tightly-coupled LIO with ikd-Tree |
| [LIO-SAM](https://github.com/TixiaoShan/LIO-SAM) | Factor graph LIO with loop closure |
| [POINT-LIO](https://github.com/hku-mars/Point-LIO) | Point-level LIO for aggressive motion |
| [Faster-LIO](https://github.com/gaoxiang12/faster-lio) | Faster variant with iVox |
| [KISS-ICP](https://github.com/PRBonn/kiss-icp) | Minimalist LiDAR odometry |
| [HDMapping](https://github.com/MapsHD/HDMapping) | Post-processing and map optimization |
| [ikd-Tree](https://github.com/hku-mars/ikd-Tree) | Incremental KD-tree |
| Forster et al. "IMU Preintegration on Manifold" | Mathematical foundation for preintegration |
