# pointcloud_concatenate

ROS 2 composable node for fusing multiple `sensor_msgs/msg/PointCloud2` lidar topics.

The current implementation is optimized for keeping up with the main lidar frame rate. The main topic drives synchronization; auxiliary topics are matched by timestamp only when a main frame is considered for fusion.

## Pipeline

1. Subscribe to all configured input topics with sensor-data QoS.
2. Store a bounded timestamp buffer per topic.
3. When a `main_topic` frame arrives, find the nearest frame from each auxiliary topic within `time_tolerance_msec`.
4. Require at least `min_topics_to_publish` unique topics. Each topic contributes at most one cloud.
5. If the oldest main frame cannot be matched and a newer main frame is already waiting, drop the old main frame to keep output current.
6. Move matched raw cloud pointers into a bounded background processing queue.
7. After matching, transform each cloud by its configured `topic_transform_xyzrpy`.
8. Convert the output fields to `x`, `y`, `z`, `intensity`, and `index`.
9. Apply crop filtering and ego-vehicle filtering.
10. Concatenate matched clouds.
11. Optionally apply one voxel filter to the concatenated cloud.
12. Publish the result.

Transforms and filters run after timestamp matching so unmatched auxiliary frames do not spend CPU on conversion or filtering.

## Build

```bash
colcon build --symlink-install --packages-select pointcloud_concatenate \
  --cmake-clean-cache \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

Dependencies used by the package include `rclcpp`, `rclcpp_components`, `sensor_msgs`, `pcl_conversions`, `point_cloud_msg_wrapper`, Eigen, PCL common/filters, and pthreads.

## Run

```bash
ros2 launch pointcloud_concatenate pointcloud_concatenate.launch.py
```

The launch file loads `pointcloud_concatenate::PointCloudOffsetConcatenationComponent` as a composable node named `concatenate_data_with_offset`.

Default input topics:

```text
/ouster/points
/perception/lidar_master_front_pointcloud
/perception/lidar_master_left_pointcloud
/perception/lidar_master_right_pointcloud
/perception/lidar_slave_front_pointcloud
/perception/lidar_slave_left_pointcloud
/perception/lidar_slave_right_pointcloud
```

Default output topic:

```text
/sensing/lidar/concatenated/pointcloud
```

## Important Parameters

| Parameter | Default | Meaning |
| --- | --- | --- |
| `output_frame` | `base_frame` launch arg | Frame id used by the published cloud. |
| `input_topics` | 7 lidar topics | Input point cloud topic list. |
| `main_topic` | `/ouster/points` | Topic that drives matching and output cadence. |
| `input_offset_msec` | all `0.0` | Per-topic timestamp offset before matching. |
| `topic_transform_xyzrpy` | launch values | Per-topic fixed extrinsic transform: `x, y, z, roll, pitch, yaw`. |
| `time_tolerance_msec` | `300.0` | Max timestamp difference for auxiliary matches. |
| `maximum_buffer_size` | `10` | Stored messages per input topic. |
| `maximum_queue_size` | `10` | ROS subscription queue depth. |
| `maximum_processing_queue_size` | `1` | Background frame-processing queue size. Old pending frames are dropped when exceeded. |
| `min_topics_to_publish` | `7` | Minimum number of unique matched topics required to publish. |
| `parallelize_transform` | `True` | Transform and convert matched clouds in parallel within one fused frame. |
| `enable_crop_filter` | `True` | Keep points inside `crop_filter_min_xyz` and `crop_filter_max_xyz`. |
| `enable_ego_vehicle_filter` | `True` | Remove points inside the ego-vehicle box. |
| `enable_voxel_filter` | `True` | Apply PCL `VoxelGrid` after concatenation. |
| `voxel_leaf_size` | `0.05` | Voxel leaf size in the same units as point coordinates, normally meters. |
| `use_reliable_output_qos` | `False` | Publish output as reliable instead of best-effort. |
| `output_qos_depth` | `10` | Output publisher queue depth. |
| `enable_performance_debug` | `False` | Print internal processing counters every 2 seconds. |

## QoS And Containers

Input subscriptions use `rclcpp::SensorDataQoS().keep_last(maximum_queue_size)`, which is best-effort by default.

Output QoS is configurable:

```bash
ros2 launch pointcloud_concatenate pointcloud_concatenate.launch.py \
  use_reliable_output_qos:=True \
  output_qos_depth:=20
```

For large `PointCloud2` messages, external CLI tools such as `ros2 topic hz` and `ros2 topic echo` can under-report the real publish rate because they are separate DDS subscribers and may drop large samples. Use `enable_performance_debug:=True` to check the node's internal `published` counter.

For same-machine deployment, prefer putting this component and downstream point-cloud consumers in the same `component_container_mt`, and keep `use_intra_process:=True` when the downstream components support it. This reduces cross-process DDS overhead for large clouds.

## Performance Debug Output

Enable:

```bash
ros2 launch pointcloud_concatenate pointcloud_concatenate.launch.py \
  enable_performance_debug:=True
```

Example log:

```text
perf: input=1278 main=108 matched=108 match_drop=0 queue_drop=1 processed=107 published=107 post_filter_skip=0 last_process_ms=56 max_process_ms=70
```

Counter meanings:

| Counter | Meaning |
| --- | --- |
| `input` | Total input callbacks from all topics. |
| `main` | Main-topic callbacks. This is the expected output cadence ceiling. |
| `matched` | Main frames that found enough unique topics. |
| `match_drop` | Main frames dropped because they did not meet `min_topics_to_publish`. |
| `queue_drop` | Matched frames dropped from the background processing queue. |
| `processed` | Frames processed by the worker. |
| `published` | Frames actually published by this node. |
| `post_filter_skip` | Matched frames skipped after transform/filter produced an invalid or empty cloud. |
| `last_process_ms` | Processing time of the most recent fused frame. |
| `max_process_ms` | Maximum observed processing time since startup. |

The internal publish rate can be estimated from two logs:

```text
rate = (published_2 - published_1) / (log_time_2 - log_time_1)
```

## Output Cloud

The output is an unorganized `PointCloud2` with:

```text
height = 1
width  = number of output points
fields = x, y, z, intensity, index
```

`index` records the source topic index from `input_topics`.
