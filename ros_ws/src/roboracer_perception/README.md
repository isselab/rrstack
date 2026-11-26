# roboracer_perception

Cone perception for the RoboRacer, two ways:

- **`yolo_node` (camera):** YOLO detects blue/yellow cones in the RGB image, the depth image gives their distance, and each cone is published as a 2D position in front of the car.
- **`lidar_cone_node` (LiDAR):** cone-sized clusters in the scan are chained into a left and a right row. The camera only checks the colour of a long link.

---

## Nodes

| Node | Status | Purpose |
|---|---|---|
| `yolo_node` | Working | Cone detection + 3D position from RGB-D |
| `lidar_cone_node` | Working (Gazebo); not yet on the car | LiDAR cones chained into left / right rows |

Waypoints from the cones are built in [`roboracer_planning`](../roboracer_planning/README.md).

---

## Run

```bash
ros2 launch roboracer_gazebo gazebo.launch.py world:=cones     # terminal 1
ros2 run roboracer_perception yolo_node                        # terminal 2
ros2 topic echo /cones/blue --once                             # terminal 3
```

Every 5 s, `yolo_node` logs a detection report: frames processed, share of frames with detections, and confidence per class.

---

## Topics

| Direction | Topic | Type |
|---|---|---|
| Subscribed | `/camera/color/image_raw` | `sensor_msgs/Image` |
| Subscribed | `/camera/depth/image_raw` | `sensor_msgs/Image` (32FC1, metres) |
| Subscribed | `/camera/color/camera_info` | `sensor_msgs/CameraInfo` |
| Published | `/cones/blue` | `geometry_msgs/PoseArray` |
| Published | `/cones/yellow` | `geometry_msgs/PoseArray` |

Cone positions are in the car's convention: **x forward, y left** (metres).

---

## How a cone position is computed

1. RGB and depth images are synchronised by timestamp.
2. YOLO returns a bounding box per cone; its centre pixel `(u, v)` is used.
3. The depth image gives the distance `z` at `(u, v)`.
4. Back-projection with the camera intrinsics: `x = (u - cx) · z / fx`.
5. Published as forward = `z`, left = `-x`.

---

## Parameters

| Parameter | Default | Description |
|---|---|---|
| `image_topic` | `/camera/color/image_raw` | RGB input |
| `depth_topic` | `/camera/depth/image_raw` | Depth input |
| `camera_info_topic` | `/camera/color/camera_info` | Intrinsics |
| `model_path` | `models/best.pt` (installed share dir) | YOLO weights |
| `confidence_threshold` | `0.05` | YOLO inference threshold |
| `blue_conf` / `yellow_conf` | `0.3` / `0.5` | Minimum confidence to publish a cone |
| `iou_threshold` | `0.4` | Non-maximum suppression |
| `max_depth` | `10.0` | Cones further away are ignored (m) |

---

## Dependencies

Python: `ultralytics` (installs `torch`), see `requirements.txt`:

```bash
pip install -r requirements.txt
```

---

## Known limitations

- The message header keeps the camera optical frame, but positions are already in car axes (x forward, y left).
- Orange cones are detected but not published.
- On the real RealSense, the default topics are `/camera/camera/color/...`; pass them with `--ros-args -p image_topic:=...`.

---

## lidar_cone_node

Started by `cone_drive_lidar.launch.py` (sim) and `cone_drive_lidar_car.launch.py` (car), see
[roboracer_planning](../roboracer_planning/README.md#lidar-cone-pipeline-no-yolo). Runs in ~1.4 ms per scan, no neural network.

```text
/scan ─► clusters ─► cone-sized clusters ─► left / right rows ─► /cones/left, /cones/right
                                              ^ colour check (camera image + depth, long links only)
```

### How it works

1. **Clusters:** neighbouring beams belong to one cluster unless the points are more than `cluster_jump` (0.15 m) apart.
2. **Cone test (geometry only):** cluster width within `cone_min_width`..`cone_max_width` (0.02–0.15 m), and the number of beams fits that width at that range (`points_ratio_min`..`max`). Range ≤ `max_range` (3.5 m). The centre is pushed back by `cone_radius`, because the LiDAR sees the near surface.
3. **Seeds:** the cone directly beside the car on each side (|x| ≤ `seed_x`). Beside the car the sign of y is always left/right, even when the car is offset or turned. A missing seed is taken one `track_width` across from the other side's seed.
4. **Rows grow forward** cone by cone: a normal link ≤ `normal_link` (1.1 m), bend ≤ `turn_max_deg` (60°). A row never comes closer than `track_min` (0.8 m) to the other row and never crosses it.
5. **Long link** (one cone missing): the next cone must be near the predicted position (`pred_tol`) **and** the camera must confirm its colour (HSV at the projected pixel, depth must match within `depth_tol`). Image and depth must be at most `colour_max_age` (0.3 s) older than the scan.
6. **No fresh colour** (camera off, old or missing, or `colour_check: false`): no long links, and short links get strict: link ≤ `track_width` − `strict_margin`, the cone stays ~1 track width from the other row. If no cone passes, the row stops there: shorter, never wrong.

Both rows are published with the scan's stamp in `base_link`. The planner treats left as blue and right as yellow.

### Topics

| Direction | Topic | Type |
|---|---|---|
| Subscribed | `/scan` | `sensor_msgs/LaserScan` |
| Subscribed (colour check) | `/camera/color/image_raw`, `/camera/depth/image_raw` (32FC1 m or 16UC1 mm), `/camera/color/camera_info` | `sensor_msgs/Image`, `CameraInfo` |
| Published | `/cones/left`, `/cones/right` | `geometry_msgs/PoseArray` (`base_link`, scan stamp) |
| Published | `/lidar_cones/markers` | `visualization_msgs/MarkerArray`: clusters (grey), rows (blue / yellow), seeds, long links (orange), colour checks |
| Published | `/lidar_cones/debug_image` | `sensor_msgs/Image`: camera image with every LiDAR cone projected onto it |

### Main parameters

| Parameter | Default | Description |
|---|---|---|
| `laser_x` | `0.37` | LiDAR ahead of `base_link` [m] |
| `max_range` | `3.5` | Ignore clusters further away [m] |
| `cone_min_width`, `cone_max_width`, `cone_radius` | `0.02`, `0.15`, `0.05` | Cone size at scan height [m] (Gazebo cones; measure on the car) |
| `track_width` | `1.35` | Sim track; the car launch sets 1.15 |
| `seed_x`, `normal_link`, `turn_max_deg`, `track_min` | `0.6`, `1.1`, `60`, `0.8` | Seeding and chaining |
| `colour_check` | `true` | `false` = LiDAR only (strict short links, no long links) |
| `colour_max_age`, `depth_tol` | `0.3`, `0.15` | Colour check freshness [s] and depth match [m] |
| `camera_x`, `camera_z` | `0.37`, `0.125` | Camera position in `base_link` [m] |
| `hsv_blue_*`, `hsv_yellow_*` | see code | Colour thresholds (check on the car's camera) |

Every 10 s the node logs stats: scans, long links made / refused, stale colour, strict scans.
