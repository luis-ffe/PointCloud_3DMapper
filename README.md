# PointCloud_3DMapper
ESP32 project with the objective of 3D mapping house divisions.

## 8x8 ToF LiDAR Mapper (WIP)
**Goal:**
The goal is to move beyond a simple sensor-read and create a self-contained mapping unit that handles its own geometry and noise filtering.

- **Edge Computing:** Offload all 3D rotation matrices and coordinate projections to the ESP32’s internal FPU.
- **Noise Reduction:** Implement on-chip artifact and outlier removal (filtering stray reflections).
- **Mechanical Expansion:** Integrate dual-axis servos for automated Pan/Tilt sweeps to increase the 8x8 FOV to a full room scan.
- **Map Persistence:** Connect to a database to save "World Cells" for later 3D exploration and navigation.

## Project Roadmap
- [x] **Real-time 3D Visualization:** 8x8 point cloud rendering using Processing (P3D).
- [x] **IMU Stabilization:** Real-time Pitch/Roll compensation to keep the map gravity-aligned.
- [x] **Planar Correction:** Rectilinear projection math to eliminate fish-eye distortion.
- [ ] **On-Board Math:** Migrate all trig and matrix operations to the ESP32 firmware.
- [ ] **Active Scanning:** Dual-servo integration for automated room sweeps.
- [ ] **Data Cleaning:** Statistical outlier removal and signal thresholding.
- [ ] **Database Integration:** Saving point cloud sessions for 3D playback.

## Math & Logic
To ensure flat walls look like straight lines, we use **Rectilinear Projection**:
$$x = d \cdot \tan(\theta_h)$$
$$y = d \cdot \tan(\theta_v)$$
$$z = d$$

The coordinates are then transformed into **World Space** via a rotation matrix derived from the IMU:
*   **Roll ($\phi$):** `atan2(ay, az)`
*   **Pitch ($\theta$):** `atan2(-ax, sqrt(ay*ay + az*az))`

## Current Tech Stack
*   **Firmware:** C++/Arduino (ESP32)
*   **Visualizer:** Processing 4 (Java / P3D)
*   **Communication:** High-speed Serial (115200 baud)
*   **Libraries:** `SparkFun_VL53L5CX`, `Adafruit_ADXL345_U`, `PeasyCam`

## Images

<img width="1193" height="871" alt="liveCeillingFlatSurface" src="https://github.com/user-attachments/assets/0ae5a94e-3f21-4dc3-ac6a-5f879c0a03d9" />

---

<img width="798" height="573" alt="liveCeilingEdge" src="https://github.com/user-attachments/assets/58d4d91c-d6ec-442b-be5c-804bfe91709b" />


---
*Note: This is a Work in Progress. Contributions and suggestions for better outlier removal algorithms are welcome!*
*Note: Mirror fuck with the readings.*
