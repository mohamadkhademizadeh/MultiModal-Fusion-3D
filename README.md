# MultiModal-Fusion-3D (Radar + Camera + LiDAR) — ROS2 Humble

A minimal, portfolio-ready **multi-sensor fusion** stack:
- **Radar** detections (range/bearing → 2D positions)
- **Camera** detections (2D bbox → bearing ray)
- **LiDAR** cluster centroids (2D)
- **Association** with gating + nearest-neighbor
- **Fusion** via weighted least-squares / covariance blending
- Outputs fused **PoseArray** + **RViz markers**

> Targets a ground-plane (x–y) world for simplicity; extend to 3D easily.

---

## Topics

**Subscribe**
- `/radar/detections` — `geometry_msgs/PoseArray` (x,y positions of radar hits)
- `/cam/detections` — `vision_msgs/Detection2DArray` (bbox center gives camera bearing)
- `/lidar/clusters` — `geometry_msgs/PoseArray` (cluster centroids in x,y) — or use `/lidar/points` and add a clusterer

**Publish**
- `/fusion/fused` — `geometry_msgs/PoseArray`
- `/fusion/markers` — `visualization_msgs/MarkerArray`

---

## Quickstart

```bash
colcon build --symlink-install
source install/setup.bash

# Run the demo simulator (radar + lidar + camera)
ros2 run mm_fusion sim_multisensor --rate 10 --targets 4 --noise 0.2

# Start the fusion node
ros2 launch mm_fusion fusion.launch.py
```

Open RViz2 and visualize `/fusion/markers` (MarkerArray) and `/fusion/fused` (PoseArray).

---

## Config
`configs/fusion.yaml`
```yaml
fusion:
  ros__parameters:
    gate_dist: 1.5          # association gate (meters)
    radar_var: 0.3          # measurement variance (m^2)
    lidar_var: 0.1
    cam_bearing_var: 0.02   # radians^2, for camera bearing line constraint
    cam_fx: 600.0           # camera intrinsics (approx)
    cam_cx: 320.0
    image_width: 640
```

---

## Notes
- Camera bearing is modeled as a **line constraint** passing through the camera origin with angle from image x to principal point.
- Fusion blends radar/lidar point estimates with the camera bearing using a **weighted least-squares** solve.
- Replace the simple simulator with your real topics to demo on robots/sims.
