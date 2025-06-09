<launch>
    <!-- Depth to PointCloud -->
    <node pkg="nodelet" type="nodelet" name="nodelet_manager" args="manager"/>
    <node pkg="nodelet" type="nodelet" name="nodelet1"
        args="load depth_image_proc/point_cloud_xyz nodelet_manager">
        <remap from="camera_info" to="/turtlebot/kobuki/realsense/depth/camera_info"/>
        <remap from="image_rect" to="/turtlebot/kobuki/realsense/depth/image_depth"/>
        <remap from="points" to="point_cloud"/>
    </node>

    <!-- Passthrough Filter (Include Ground) -->
    <node pkg="nodelet" type="nodelet" name="passthrough" args="load pcl/PassThrough nodelet_manager" output="screen">
        <remap from="~input" to="/point_cloud"/>
        <remap from="~output" to="/filtered_cloud"/>
        <rosparam>
            filter_field_name: z
            filter_limit_min: -0.5  <!-- Include ground -->
            filter_limit_max: 2.0
            keep_organized: false   <!-- Remove NaNs -->
        </rosparam>
    </node>

    <!-- Bridge node to activate octomap server -->
    <node pkg="hands_on_planning_project" type="pc_activation_bridge_node.py" name="pc_activation_bridge_node" output="screen" />

    <!-- OctoMap Server -->
    <node pkg="octomap_server" type="octomap_server_node" name="octomap">
        <remap from="/cloud_in" to="/exploration_cloud_in"/>
        <param name="frame_id" value="world_ned"/>
        <param name="base_frame_id" value="turtlebot/base_link"/>
        <param name="resolution" value="0.03"/>
        <param name="sensor_model/max_range" value="2"/>
        <param name="filter_ground" value="true"/>
        <param name="ground_filter/distance" value="0.15"/>
        <param name="ground_filter/angle" value="0.15"/>
        <param name="ground_filter/plane_distance" value="0.16"/>
        <param name="pointcloud_min_z" value="-1"/>
        <param name="pointcloud_max_z" value="2"/>
        <param name="latch" value="false"/>
        <param name="tf_buffer" value="2.0"/>
        <param name="occupancy_thres" value="0.75"/>
    </node>
</launch>

---

## Section Explanations

---

![octomap](https://github.com/user-attachments/assets/3e298e68-2db1-4663-8a6a-0e26d21fe9ef)

### 1. Depth to PointCloud

- Starts a `nodelet_manager` to manage and group nodelets in a single process.
- Loads `depth_image_proc/point_cloud_xyz` nodelet to convert a depth image to a point cloud.

#### Remappings:

- `camera_info`: Camera intrinsic parameters. Needed for accurate point projection.
- `image_rect`: Input depth image.
- `points`: Output point cloud, remapped to `point_cloud`.

Check that the depth camera is calibrated and that all topics are publishing. Otherwise, no cloud will be generated.

---

### 2. Passthrough Filter (Z Axis)

Applies a Z-axis filter to the point cloud using PCL’s PassThrough filter.

- `filter_field_name: z` — Filters based on height.
- `filter_limit_min: -0.5` — Points below -0.5 meters are dropped.
- `filter_limit_max: 2.0` — Points above 2.0 meters are dropped.
- `keep_organized: false` — Output is unorganized and NaNs are removed.

#### Tuning:

- If your sensor is close to the floor, increase `filter_limit_min` to -0.1 or 0.0 to suppress false ground noise.
- Adjust `filter_limit_max` depending on room ceiling. Use 1.5–2.5 for indoor robots.
- Use `keep_organized: true` if downstream algorithms need organized cloud format.

---

### 3. Bridge Node

Custom node `pc_activation_bridge_node.py` (assumed functionality):

- Activates or throttles OctoMap input.
- Forwards `/filtered_cloud` to `/exploration_cloud_in` under certain conditions (e.g. exploration mode).

Verify whether it republishes directly or modifies data/timing.

---

### 4. OctoMap Server Parameters

---

#### `frame_id: world_ned`

- Sets the global coordinate frame for OctoMap output.
- Must have a valid TF transform from point cloud frame to this frame.
- `world_ned` implies a North-East-Down system, not standard in ROS (default: `/map`).

**Tune**: Use `odom` or `map` unless you have a custom NED navigation stack.

---

#### `base_frame_id: turtlebot/base_link`

- The robot base frame used for ground filtering.
- This should be located near the robot’s wheels or base footprint.

**Tune**: Use a frame that is rigid and has consistent TF to sensor frame. Avoid frames affected by sensor tilt or jitter.

---

#### `resolution: 0.03`

- Sets voxel size in meters.
- Smaller = higher accuracy, more RAM and CPU.
- Larger = faster but lower detail.

**Tune**:

- Use 0.02–0.03 for indoor navigation with narrow hallways.
- Use 0.05–0.10 for outdoor wide areas or low-precision needs.

---

#### `sensor_model/max_range: 2`

- Discards points beyond 2 meters.
- Helps eliminate noise and false hits at long distances.

**Tune**:

- Use actual sensor performance data (from specs or real tests).
- Set to 3–5 for Intel RealSense or Velodyne in large rooms.
- Use 2 for reliable indoor detection.

---

#### `filter_ground: true`

- Enables ground plane detection and removal.
- Prevents floor from being marked as occupied.

**Tune**:

- Always true for flat indoor environments.
- Set false only if floor needs to be mapped (e.g., sloped terrain or stairs).

---

#### `ground_filter/distance: 0.15`

- Vertical distance from point to ground plane to be considered "ground".

**Tune**:

- Increase to 0.2 if robot sees rough floors or shallow steps as obstacles.
- Use 0.05 in flat, clean rooms.

---

#### `ground_filter/angle: 0.15`

- Maximum angle deviation (in radians) from horizontal to still be ground.
- 0.15 rad = 8.6°.

**Tune**:

- Use 0.1 for strict flat detection.
- Use 0.2–0.3 for rough environments.

---

#### `ground_filter/plane_distance: 0.16`

- Distance of the detected plane from the base frame’s z = 0.
- Needed to tolerate small calibration offsets.

**Tune**:

- Use 0.05–0.10 for tightly calibrated robots.
- Raise to 0.15–0.2 if your sensor sits higher or TF has drift.

---

#### `pointcloud_min_z: -1`

- Discards all points below this height (in sensor frame).

**Tune**:

- Set to -0.2 if floor clutter exists and you still want to see the floor.
- Set to 0 if you want to fully exclude ground-facing noise.

---

#### `pointcloud_max_z: 2`

- Discards all points above this height.

**Tune**:

- Use 1.5–2.0 indoors.
- Raise to 3–4 for outdoor or multi-floor mapping.

---

#### `latch: false`

- Controls whether published messages are latched (i.e., persist for new subscribers).

**Tune**:

- Use false for real-time mapping where topics are updated frequently.
- Use true only if map is static and you want consistent visualization on reconnect.

---

#### `tf_buffer: 2.0`

- Buffer length for TF lookup in seconds.

**Tune**:

- Use 1.0–2.0 for stable TF pipelines.
- Increase if TF updates are delayed or sensor data is slow.

---

#### `occupancy_thres: 0.75`

- Threshold above which a voxel is considered occupied.
- Internally uses log-odds.

**Tune**:

- Use 0.7–0.8 for conservative maps (only high-certainty obstacles are marked).
- Lower to 0.6–0.7 if obstacles are being missed.
- Raise to 0.8–0.9 to reduce false positives at the cost of underestimating risk.

---

## Summary Table

| Parameter                    | Purpose                                 | Recommended Range   | Tuning Strategy                                                        |
|-----------------------------|-----------------------------------------|----------------------|------------------------------------------------------------------------|
| `frame_id`                  | Global frame for map                    | `map`, `odom`, or `world_ned` | Must match TF setup                                                  |
| `base_frame_id`             | Base for ground plane detection         | robot base link       | Use stable, fixed frame                                               |
| `resolution`                | Voxel size                              | 0.02 – 0.05           | Lower for tight environments, higher for speed                        |
| `sensor_model/max_range`   | Cutoff distance for valid points        | 2 – 5                 | Match sensor specs                                                    |
| `filter_ground`             | Ground removal toggle                   | true/false            | True for indoor, false if you want to map the floor                   |
| `ground_filter/distance`   | Z-range threshold for ground detection  | 0.05 – 0.2            | Increase for rough or tilted ground                                   |
| `ground_filter/angle`      | Angular deviation from horizontal       | 0.1 – 0.3 rad         | Higher for outdoor, uneven terrain                                    |
| `ground_filter/plane_distance` | Offset tolerance from z=0            | 0.05 – 0.2            | Match sensor height and calibration accuracy                          |
| `pointcloud_min_z`         | Min Z threshold for cloud inclusion     | -1 to 0               | Suppress ground clutter                                               |
| `pointcloud_max_z`         | Max Z threshold                         | 1.5 – 3               | Remove ceiling or upper clutter                                       |
| `latch`                    | Latching for visualization              | true/false            | False for live mapping                                                |
| `tf_buffer`                | TF data tolerance window                | 1.0 – 2.0             | Raise if transforms arrive slowly                                     |
| `occupancy_thres`          | Occupied probability threshold          | 0.6 – 0.9             | Lower for aggressive marking, higher for cautious maps                |
