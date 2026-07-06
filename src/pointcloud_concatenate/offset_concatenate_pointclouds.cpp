#include "pointcloud_concatenate/offset_concatenate_pointclouds.hpp"

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <pcl_conversions/pcl_conversions.h>

#include <pcl/filters/voxel_grid.h>

#include <Eigen/Geometry>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <future>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace pointcloud_concatenate
{

PointCloudOffsetConcatenationComponent::PointCloudOffsetConcatenationComponent(
  const rclcpp::NodeOptions & node_options)
: Node("point_cloud_offset_concatenator_component", node_options)
{
  std::vector<double> topic_transform_xyzrpy;

  // Set parameters
  {
    output_frame_ = static_cast<std::string>(declare_parameter("output_frame", ""));
    if (output_frame_.empty()) {
      RCLCPP_ERROR(get_logger(), "Need an 'output_frame' parameter to be set before continuing!");
      return;
    }

    declare_parameter("input_topics", std::vector<std::string>());
    input_topics_ = get_parameter("input_topics").as_string_array();
    if (input_topics_.empty()) {
      RCLCPP_ERROR(get_logger(), "Need a 'input_topics' parameter to be set before continuing!");
      return;
    }
    if (input_topics_.size() == 1) {
      RCLCPP_ERROR(get_logger(), "Only one topic given. Need at least two topics to continue.");
      return;
    }

    main_topic_ = declare_parameter("main_topic", input_topics_.front());
    if (std::find(input_topics_.begin(), input_topics_.end(), main_topic_) == input_topics_.end()) {
      RCLCPP_ERROR(
        get_logger(),
        "main_topic '%s' is not included in input_topics.",
        main_topic_.c_str());
      return;
    }
    RCLCPP_INFO(get_logger(), "main_topic: %s", main_topic_.c_str());

    input_offset_msec_ = declare_parameter("input_offset_msec", std::vector<double>{});
    if (!input_offset_msec_.empty() && input_topics_.size() != input_offset_msec_.size()) {
      RCLCPP_ERROR(get_logger(), "The number of topics does not match the number of offsets.");
      return;
    }

    for (const auto & offset : input_offset_msec_) {
      RCLCPP_INFO(get_logger(), "Offset: %f", offset);
    }

    angle_limit_lidar_index_ = declare_parameter("angle_limit_lidar_index", -1);
    RCLCPP_INFO(get_logger(), "angle_limit_lidar_index: %d", angle_limit_lidar_index_);

    if (angle_limit_lidar_index_ > static_cast<int8_t>(input_topics_.size()) - 1) {
      RCLCPP_ERROR(get_logger(), "The angle_limit_lidar_index is out of range.");
      return;
    }

    auto angle_range_deg = declare_parameter("angle_range_deg", std::vector<double>{});
    if (angle_range_deg.size() != 2) {
      RCLCPP_ERROR(get_logger(), "The angle range must be a vector of two elements.");
      return;
    }

    constexpr double pi = 3.14159265358979323846;
    for (const auto & angle_deg : angle_range_deg) {
      RCLCPP_INFO(get_logger(), "angle_range: %f", angle_deg);
      angle_range_.push_back(angle_deg * pi / 180.0);
    }

    topic_transform_xyzrpy = declare_parameter(
      "topic_transform_xyzrpy", std::vector<double>(input_topics_.size() * 6, 0.0));
    if (topic_transform_xyzrpy.size() != input_topics_.size() * 6) {
      RCLCPP_ERROR(
        get_logger(),
        "topic_transform_xyzrpy must contain %zu values (6 values per topic, same order as input_topics).",
        input_topics_.size() * 6);
      return;
    }

    // 时间匹配容差参数（毫秒）
    time_tolerance_msec_ = declare_parameter("time_tolerance_msec", 110.0);
    RCLCPP_INFO(get_logger(), "time_tolerance_msec: %f", time_tolerance_msec_);

    const auto maximum_buffer_size_param = declare_parameter(
      "maximum_buffer_size", static_cast<int>(maximum_buffer_size_));
    if (maximum_buffer_size_param < 1) {
      RCLCPP_ERROR(get_logger(), "maximum_buffer_size must be >= 1.");
      return;
    }
    maximum_buffer_size_ = static_cast<size_t>(maximum_buffer_size_param);
    RCLCPP_INFO(get_logger(), "maximum_buffer_size: %zu", maximum_buffer_size_);

    maximum_queue_size_ = declare_parameter("maximum_queue_size", maximum_queue_size_);
    if (maximum_queue_size_ < 1) {
      RCLCPP_ERROR(get_logger(), "maximum_queue_size must be >= 1.");
      return;
    }
    RCLCPP_INFO(get_logger(), "maximum_queue_size: %d", maximum_queue_size_);

    const auto maximum_processing_queue_size_param = declare_parameter(
      "maximum_processing_queue_size", static_cast<int>(maximum_processing_queue_size_));
    if (maximum_processing_queue_size_param < 1) {
      RCLCPP_ERROR(get_logger(), "maximum_processing_queue_size must be >= 1.");
      return;
    }
    maximum_processing_queue_size_ = static_cast<size_t>(maximum_processing_queue_size_param);
    RCLCPP_INFO(get_logger(), "maximum_processing_queue_size: %zu", maximum_processing_queue_size_);

    parallelize_transform_ = declare_parameter("parallelize_transform", true);
    RCLCPP_INFO(get_logger(), "parallelize_transform: %s", parallelize_transform_ ? "true" : "false");

    enable_performance_debug_ = declare_parameter("enable_performance_debug", false);
    RCLCPP_INFO(get_logger(), "enable_performance_debug: %s", enable_performance_debug_ ? "true" : "false");

    use_reliable_output_qos_ = declare_parameter("use_reliable_output_qos", false);
    output_qos_depth_ = declare_parameter("output_qos_depth", maximum_queue_size_);
    if (output_qos_depth_ < 1) {
      RCLCPP_ERROR(get_logger(), "output_qos_depth must be >= 1.");
      return;
    }
    RCLCPP_INFO(
      get_logger(), "output QoS: reliability=%s, depth=%d",
      use_reliable_output_qos_ ? "reliable" : "best_effort", output_qos_depth_);

    const auto min_topics_to_publish_param = declare_parameter(
      "min_topics_to_publish", static_cast<int>(min_topics_to_publish_));
    if (min_topics_to_publish_param < 1) {
      RCLCPP_ERROR(get_logger(), "min_topics_to_publish must be >= 1.");
      return;
    }
    min_topics_to_publish_ = static_cast<size_t>(min_topics_to_publish_param);
    if (min_topics_to_publish_ < 1 || min_topics_to_publish_ > input_topics_.size()) {
      RCLCPP_ERROR(
        get_logger(),
        "min_topics_to_publish must be in [1, %zu]. Current value: %zu",
        input_topics_.size(), min_topics_to_publish_);
      return;
    }
    RCLCPP_INFO(get_logger(), "min_topics_to_publish: %zu", min_topics_to_publish_);

    // 可选体素下采样参数
    enable_voxel_filter_ = declare_parameter("enable_voxel_filter", false);
    voxel_leaf_size_ = declare_parameter("voxel_leaf_size", 0.05);
    RCLCPP_INFO(get_logger(), "enable_voxel_filter: %s, voxel_leaf_size: %f",
                enable_voxel_filter_ ? "true" : "false", voxel_leaf_size_);

    enable_crop_filter_ = declare_parameter("enable_crop_filter", true);
    crop_filter_min_xyz_ = declare_parameter(
      "crop_filter_min_xyz", std::vector<double>{-80.0, -40.0, -5.0});
    crop_filter_max_xyz_ = declare_parameter(
      "crop_filter_max_xyz", std::vector<double>{120.0, 40.0, 5.0});
    if (crop_filter_min_xyz_.size() != 3 || crop_filter_max_xyz_.size() != 3) {
      RCLCPP_ERROR(
        get_logger(),
        "crop_filter_min_xyz and crop_filter_max_xyz must both contain 3 values.");
      return;
    }
    for (size_t i = 0; i < 3; ++i) {
      if (crop_filter_min_xyz_[i] >= crop_filter_max_xyz_[i]) {
        RCLCPP_ERROR(
          get_logger(),
          "crop filter min value must be smaller than max value at axis index %zu.", i);
        return;
      }
    }
    RCLCPP_INFO(
      get_logger(),
      "enable_crop_filter: %s, min_xyz=(%.3f, %.3f, %.3f), max_xyz=(%.3f, %.3f, %.3f)",
      enable_crop_filter_ ? "true" : "false",
      crop_filter_min_xyz_[0], crop_filter_min_xyz_[1], crop_filter_min_xyz_[2],
      crop_filter_max_xyz_[0], crop_filter_max_xyz_[1], crop_filter_max_xyz_[2]);

    enable_ego_vehicle_filter_ = declare_parameter("enable_ego_vehicle_filter", true);
    ego_vehicle_filter_min_xyz_ = declare_parameter(
      "ego_vehicle_filter_min_xyz", std::vector<double>{-2.5, -1.2, -2.0});
    ego_vehicle_filter_max_xyz_ = declare_parameter(
      "ego_vehicle_filter_max_xyz", std::vector<double>{3.5, 1.2, 0.5});
    if (ego_vehicle_filter_min_xyz_.size() != 3 || ego_vehicle_filter_max_xyz_.size() != 3) {
      RCLCPP_ERROR(
        get_logger(),
        "ego_vehicle_filter_min_xyz and ego_vehicle_filter_max_xyz must both contain 3 values.");
      return;
    }
    for (size_t i = 0; i < 3; ++i) {
      if (ego_vehicle_filter_min_xyz_[i] >= ego_vehicle_filter_max_xyz_[i]) {
        RCLCPP_ERROR(
          get_logger(),
          "ego vehicle filter min value must be smaller than max value at axis index %zu.", i);
        return;
      }
    }
    RCLCPP_INFO(
      get_logger(),
      "enable_ego_vehicle_filter: %s, min_xyz=(%.3f, %.3f, %.3f), max_xyz=(%.3f, %.3f, %.3f)",
      enable_ego_vehicle_filter_ ? "true" : "false",
      ego_vehicle_filter_min_xyz_[0], ego_vehicle_filter_min_xyz_[1], ego_vehicle_filter_min_xyz_[2],
      ego_vehicle_filter_max_xyz_[0], ego_vehicle_filter_max_xyz_[1], ego_vehicle_filter_max_xyz_[2]);
  }

  // Initialize offset map
  {
    if (input_offset_msec_.empty()) {
      input_offset_msec_.resize(input_topics_.size(), 0.0);
    }

    for (size_t i = 0; i < input_offset_msec_.size(); ++i) {
      offset_map_msec_[input_topics_[i]] = input_offset_msec_[i];
      std::cout << "offset_map_msec_[" << input_topics_[i] << "] = "
                << offset_map_msec_[input_topics_[i]] << std::endl;
    }
  }

  // Initialize topic-fixed transforms.
  //
  // This replaces the old frame_id + TF transform path.
  // Every input topic is transformed by a hard-coded transform according to its topic name.
  initTopicFixedTransforms(topic_transform_xyzrpy);

  // Output Publishers
  {
    auto output_qos = rclcpp::QoS(rclcpp::KeepLast(output_qos_depth_));
    if (use_reliable_output_qos_) {
      output_qos.reliable();
    } else {
      output_qos.best_effort();
    }

    pub_output_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "output", output_qos);
  }

  // Subscribers
  {
    input_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    rclcpp::SubscriptionOptions subscription_options;
    subscription_options.callback_group = input_callback_group_;

    RCLCPP_INFO_STREAM(get_logger(), "Subscribing to " << input_topics_.size() << " user given topics as inputs:");
    for (auto & input_topic : input_topics_) {
      RCLCPP_INFO_STREAM(get_logger(), " - " << input_topic);
    }

    filters_.resize(input_topics_.size());

    for (size_t d = 0; d < input_topics_.size(); ++d) {
      points_[input_topics_[d]] = nullptr;
      points_stamp_[input_topics_[d]] = 0;

      std::function<void(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)> cb = std::bind(
        &PointCloudOffsetConcatenationComponent::cloud_callback, this, std::placeholders::_1,
        input_topics_[d]);

      filters_[d] = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        input_topics_[d], rclcpp::SensorDataQoS().keep_last(maximum_queue_size_), cb,
        subscription_options);
    }
  }

  processing_worker_ = std::thread(
    &PointCloudOffsetConcatenationComponent::processing_worker_loop, this);
}

PointCloudOffsetConcatenationComponent::~PointCloudOffsetConcatenationComponent()
{
  {
    std::lock_guard<std::mutex> lock(processing_mutex_);
    stop_processing_worker_ = true;
  }
  processing_cv_.notify_all();
  if (processing_worker_.joinable()) {
    processing_worker_.join();
  }
}

void PointCloudOffsetConcatenationComponent::initTopicFixedTransforms(
  const std::vector<double> & topic_transform_xyzrpy)
{
  topic_fixed_tf_map_.clear();

  auto make_tf = [](float x, float y, float z, float roll, float pitch, float yaw) {
    Eigen::Affine3f T = Eigen::Affine3f::Identity();

    T.translation() << x, y, z;

    Eigen::AngleAxisf rx(roll, Eigen::Vector3f::UnitX());
    Eigen::AngleAxisf ry(pitch, Eigen::Vector3f::UnitY());
    Eigen::AngleAxisf rz(yaw, Eigen::Vector3f::UnitZ());

    // ROS static_transform_publisher 的 RPY 习惯：
    // roll pitch yaw
    //
    // 对应旋转矩阵：
    // R = Rz(yaw) * Ry(pitch) * Rx(roll)
    T.linear() = (rz * ry * rx).toRotationMatrix();

    return T;
  };

  // 顺序与 input_topics 完全一致：每 6 个数对应一个 topic
  // [x, y, z, roll, pitch, yaw]
  for (size_t i = 0; i < input_topics_.size(); ++i) {
    const size_t base = i * 6;
    const auto & topic_name = input_topics_[i];
    topic_fixed_tf_map_[topic_name] = make_tf(
      static_cast<float>(topic_transform_xyzrpy[base + 0]),
      static_cast<float>(topic_transform_xyzrpy[base + 1]),
      static_cast<float>(topic_transform_xyzrpy[base + 2]),
      static_cast<float>(topic_transform_xyzrpy[base + 3]),
      static_cast<float>(topic_transform_xyzrpy[base + 4]),
      static_cast<float>(topic_transform_xyzrpy[base + 5]));

    RCLCPP_INFO(
      get_logger(), "topic tf [%s]: xyz=(%.6f, %.6f, %.6f) rpy=(%.6f, %.6f, %.6f)",
      topic_name.c_str(),
      topic_transform_xyzrpy[base + 0], topic_transform_xyzrpy[base + 1], topic_transform_xyzrpy[base + 2],
      topic_transform_xyzrpy[base + 3], topic_transform_xyzrpy[base + 4], topic_transform_xyzrpy[base + 5]);
  }

  RCLCPP_INFO(
    get_logger(), "Loaded %zu topic-fixed transforms. Output frame: %s",
    topic_fixed_tf_map_.size(), output_frame_.c_str());
}

sensor_msgs::msg::PointCloud2::SharedPtr
PointCloudOffsetConcatenationComponent::transformPointCloudByTopic(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr & input_ptr, const std::string & topic)
{
  auto it = topic_fixed_tf_map_.find(topic);

  if (it == topic_fixed_tf_map_.end()) {
    RCLCPP_ERROR(
      get_logger(),
      "No fixed transform for topic: %s. Please add it in initTopicFixedTransforms().",
      topic.c_str());
    return nullptr;
  }

  const Eigen::Affine3f & T = it->second;

  auto output_ptr = std::make_shared<sensor_msgs::msg::PointCloud2>();
  *output_ptr = *input_ptr;

  // 变换后统一认为处于 output_frame_ 下。
  // output_frame_ 应该设置成 /ouster/points 的真实 header.frame_id。
  output_ptr->header.frame_id = output_frame_;

  sensor_msgs::PointCloud2Iterator<float> iter_x(*output_ptr, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(*output_ptr, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(*output_ptr, "z");

  for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
    Eigen::Vector3f p_in(*iter_x, *iter_y, *iter_z);
    Eigen::Vector3f p_out = T * p_in;

    *iter_x = p_out.x();
    *iter_y = p_out.y();
    *iter_z = p_out.z();
  }

  return output_ptr;
}

sensor_msgs::msg::PointCloud2::SharedPtr
PointCloudOffsetConcatenationComponent::transformAndConvertCloudByTopic(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr & input_ptr,
  const std::string & topic, const uint8_t topic_index)
{
  auto it = topic_fixed_tf_map_.find(topic);

  if (it == topic_fixed_tf_map_.end()) {
    RCLCPP_ERROR(
      get_logger(),
      "No fixed transform for topic: %s. Please add it in initTopicFixedTransforms().",
      topic.c_str());
    return nullptr;
  }

  const Eigen::Affine3f & T = it->second;
  const size_t input_point_num =
    static_cast<size_t>(input_ptr->width) * static_cast<size_t>(input_ptr->height);

  auto output_ptr = std::make_shared<sensor_msgs::msg::PointCloud2>();
  output_ptr->header = input_ptr->header;
  output_ptr->header.frame_id = output_frame_;
  output_ptr->height = 1;
  output_ptr->width = static_cast<uint32_t>(input_point_num);
  output_ptr->is_dense = input_ptr->is_dense;
  output_ptr->is_bigendian = false;

  sensor_msgs::PointCloud2Modifier output_modifier(*output_ptr);

  output_modifier.setPointCloud2Fields(
    5,
    "x", 1, sensor_msgs::msg::PointField::FLOAT32,
    "y", 1, sensor_msgs::msg::PointField::FLOAT32,
    "z", 1, sensor_msgs::msg::PointField::FLOAT32,
    "intensity", 1, sensor_msgs::msg::PointField::FLOAT32,
    "index", 1, sensor_msgs::msg::PointField::UINT8);
  output_modifier.resize(input_point_num);

  const bool has_intensity = std::any_of(
    input_ptr->fields.begin(),
    input_ptr->fields.end(),
    [](const auto & field) { return field.name == "intensity"; });

  sensor_msgs::PointCloud2ConstIterator<float> in_it_x(*input_ptr, "x");
  sensor_msgs::PointCloud2ConstIterator<float> in_it_y(*input_ptr, "y");
  sensor_msgs::PointCloud2ConstIterator<float> in_it_z(*input_ptr, "z");

  sensor_msgs::PointCloud2Iterator<float> out_it_x(*output_ptr, "x");
  sensor_msgs::PointCloud2Iterator<float> out_it_y(*output_ptr, "y");
  sensor_msgs::PointCloud2Iterator<float> out_it_z(*output_ptr, "z");
  sensor_msgs::PointCloud2Iterator<float> out_it_intensity(*output_ptr, "intensity");
  sensor_msgs::PointCloud2Iterator<uint8_t> out_it_index(*output_ptr, "index");

  size_t output_count = 0;

  if (has_intensity) {
    sensor_msgs::PointCloud2ConstIterator<float> in_it_intensity(*input_ptr, "intensity");

    for (; in_it_x != in_it_x.end();
         ++in_it_x, ++in_it_y, ++in_it_z, ++in_it_intensity) {
      const Eigen::Vector3f p_out = T * Eigen::Vector3f(*in_it_x, *in_it_y, *in_it_z);

      if (angle_limit_lidar_index_ >= 0 && topic_index == angle_limit_lidar_index_) {
        if (is_in_side_lidar_area(p_out.x(), p_out.y())) {
          continue;
        }
      }
      if (enable_crop_filter_ &&
        !is_in_crop_filter_box(p_out.x(), p_out.y(), p_out.z()))
      {
        continue;
      }
      if (enable_ego_vehicle_filter_ &&
        is_in_ego_vehicle_filter_box(p_out.x(), p_out.y(), p_out.z()))
      {
        continue;
      }

      *out_it_x = p_out.x();
      *out_it_y = p_out.y();
      *out_it_z = p_out.z();
      *out_it_intensity = *in_it_intensity;
      *out_it_index = topic_index;

      ++out_it_x;
      ++out_it_y;
      ++out_it_z;
      ++out_it_intensity;
      ++out_it_index;
      ++output_count;
    }
  } else {
    for (; in_it_x != in_it_x.end(); ++in_it_x, ++in_it_y, ++in_it_z) {
      const Eigen::Vector3f p_out = T * Eigen::Vector3f(*in_it_x, *in_it_y, *in_it_z);

      if (angle_limit_lidar_index_ >= 0 && topic_index == angle_limit_lidar_index_) {
        if (is_in_side_lidar_area(p_out.x(), p_out.y())) {
          continue;
        }
      }
      if (enable_crop_filter_ &&
        !is_in_crop_filter_box(p_out.x(), p_out.y(), p_out.z()))
      {
        continue;
      }
      if (enable_ego_vehicle_filter_ &&
        is_in_ego_vehicle_filter_box(p_out.x(), p_out.y(), p_out.z()))
      {
        continue;
      }

      *out_it_x = p_out.x();
      *out_it_y = p_out.y();
      *out_it_z = p_out.z();
      *out_it_intensity = 0.0f;
      *out_it_index = topic_index;

      ++out_it_x;
      ++out_it_y;
      ++out_it_z;
      ++out_it_intensity;
      ++out_it_index;
      ++output_count;
    }
  }

  if (output_count != input_point_num) {
    output_modifier.resize(output_count);
  }

  output_ptr->height = 1;
  output_ptr->width = static_cast<uint32_t>(output_count);
  output_ptr->row_step = output_ptr->point_step * output_ptr->width;

  return output_ptr;
}

int8_t PointCloudOffsetConcatenationComponent::get_topic_index(const std::string & topic_name) const
{
  auto it = std::find(input_topics_.begin(), input_topics_.end(), topic_name);

  if (it != input_topics_.end()) {
    return std::distance(input_topics_.begin(), it);
  } else {
    RCLCPP_ERROR(this->get_logger(), "Topic %s not found in input_topics_", topic_name.c_str());
    return -1;
  }
}

void PointCloudOffsetConcatenationComponent::combineClouds(
  const std::vector<sensor_msgs::msg::PointCloud2::SharedPtr> & clouds,
  std::unique_ptr<sensor_msgs::msg::PointCloud2> & concat_cloud_ptr)
{
  size_t total_points = 0;
  size_t total_bytes = 0;
  sensor_msgs::msg::PointCloud2::SharedPtr first_cloud = nullptr;

  for (const auto & cloud_ptr : clouds) {
    if (cloud_ptr == nullptr || cloud_ptr->width == 0) {
      continue;
    }

    if (first_cloud == nullptr) {
      first_cloud = cloud_ptr;
    }

    total_points += static_cast<size_t>(cloud_ptr->width) * static_cast<size_t>(cloud_ptr->height);
    total_bytes += cloud_ptr->data.size();
  }

  if (first_cloud == nullptr || total_points == 0) {
    return;
  }

  concat_cloud_ptr = std::make_unique<sensor_msgs::msg::PointCloud2>();
  concat_cloud_ptr->header = first_cloud->header;
  concat_cloud_ptr->header.frame_id = output_frame_;
  concat_cloud_ptr->height = 1;
  concat_cloud_ptr->width = static_cast<uint32_t>(total_points);
  concat_cloud_ptr->fields = first_cloud->fields;
  concat_cloud_ptr->is_bigendian = first_cloud->is_bigendian;
  concat_cloud_ptr->point_step = first_cloud->point_step;
  concat_cloud_ptr->row_step = concat_cloud_ptr->point_step * concat_cloud_ptr->width;
  concat_cloud_ptr->is_dense = first_cloud->is_dense;
  concat_cloud_ptr->data.resize(total_bytes);

  size_t offset = 0;
  for (const auto & cloud_ptr : clouds) {
    if (cloud_ptr == nullptr || cloud_ptr->data.empty()) {
      continue;
    }

    std::copy(cloud_ptr->data.begin(), cloud_ptr->data.end(), concat_cloud_ptr->data.begin() + offset);
    offset += cloud_ptr->data.size();
    concat_cloud_ptr->is_dense = concat_cloud_ptr->is_dense && cloud_ptr->is_dense;
  }

  if (concat_cloud_ptr->row_step != concat_cloud_ptr->data.size()) {
    RCLCPP_WARN(
      this->get_logger(),
      "PointCloud2 row_step mismatch: row_step=%u, data_size=%zu. Reset row_step to data size.",
      concat_cloud_ptr->row_step,
      concat_cloud_ptr->data.size());

    concat_cloud_ptr->row_step = static_cast<uint32_t>(concat_cloud_ptr->data.size());
    concat_cloud_ptr->width = concat_cloud_ptr->point_step == 0
      ? 0
      : static_cast<uint32_t>(concat_cloud_ptr->data.size() / concat_cloud_ptr->point_step);
  }
}


void PointCloudOffsetConcatenationComponent::publish(
  const std::vector<sensor_msgs::msg::PointCloud2::SharedPtr> & clouds)
{
  std::unique_ptr<sensor_msgs::msg::PointCloud2> concat_cloud_ptr = nullptr;

  combineClouds(clouds, concat_cloud_ptr);

  if (concat_cloud_ptr) {
    if (enable_voxel_filter_ && concat_cloud_ptr->width > 0) {
      pcl::PCLPointCloud2 pcl_pc2;
      pcl_conversions::toPCL(*concat_cloud_ptr, pcl_pc2);
      pcl::PCLPointCloud2::Ptr pcl_pc2_ptr(new pcl::PCLPointCloud2(pcl_pc2));
      pcl::PCLPointCloud2::Ptr pcl_filtered_ptr(new pcl::PCLPointCloud2());

      pcl::VoxelGrid<pcl::PCLPointCloud2> sor;
      sor.setInputCloud(pcl_pc2_ptr);
      sor.setLeafSize(
        static_cast<float>(voxel_leaf_size_), static_cast<float>(voxel_leaf_size_),
        static_cast<float>(voxel_leaf_size_));
      sor.filter(*pcl_filtered_ptr);

      sensor_msgs::msg::PointCloud2 filtered_msg;
      pcl_conversions::fromPCL(*pcl_filtered_ptr, filtered_msg);
      filtered_msg.header = concat_cloud_ptr->header;
      concat_cloud_ptr = std::make_unique<sensor_msgs::msg::PointCloud2>(std::move(filtered_msg));
    }

    RCLCPP_DEBUG(
      this->get_logger(), "Publishing a pointcloud message with %d points.\n",
      concat_cloud_ptr->width);
    pub_output_->publish(std::move(concat_cloud_ptr));
  } else {
    RCLCPP_WARN(this->get_logger(), "concat_cloud_ptr is nullptr, skipping pointcloud publish.");
  }
}

bool PointCloudOffsetConcatenationComponent::is_in_side_lidar_area(const float x, const float y) const
{
  if (x < 0.0) {
    return false;
  }

  const float angle = std::atan2(y, x);
  const float right_angle = angle_range_[0];
  const float left_angle = angle_range_[1];

  if (angle < right_angle || angle > left_angle) {
    return true;
  }

  return false;
}

bool PointCloudOffsetConcatenationComponent::is_in_crop_filter_box(
  const float x, const float y, const float z) const
{
  return x >= crop_filter_min_xyz_[0] && x <= crop_filter_max_xyz_[0] &&
         y >= crop_filter_min_xyz_[1] && y <= crop_filter_max_xyz_[1] &&
         z >= crop_filter_min_xyz_[2] && z <= crop_filter_max_xyz_[2];
}

bool PointCloudOffsetConcatenationComponent::is_in_ego_vehicle_filter_box(
  const float x, const float y, const float z) const
{
  return x >= ego_vehicle_filter_min_xyz_[0] && x <= ego_vehicle_filter_max_xyz_[0] &&
         y >= ego_vehicle_filter_min_xyz_[1] && y <= ego_vehicle_filter_max_xyz_[1] &&
         z >= ego_vehicle_filter_min_xyz_[2] && z <= ego_vehicle_filter_max_xyz_[2];
}

void PointCloudOffsetConcatenationComponent::convertToXYZIICloud(
  const sensor_msgs::msg::PointCloud2::SharedPtr & input_ptr,
  sensor_msgs::msg::PointCloud2::SharedPtr & output_ptr,
  const uint8_t topic_index)
{
  // 统一转成非 organized 点云，避免 height/width/row_step 混乱
  const size_t input_point_num =
    static_cast<size_t>(input_ptr->width) * static_cast<size_t>(input_ptr->height);

  output_ptr->header = input_ptr->header;
  output_ptr->height = 1;
  output_ptr->width = static_cast<uint32_t>(input_point_num);
  output_ptr->is_dense = input_ptr->is_dense;
  output_ptr->is_bigendian = input_ptr->is_bigendian;

  sensor_msgs::PointCloud2Modifier output_modifier(*output_ptr);

  output_modifier.setPointCloud2Fields(
    5,
    "x", 1, sensor_msgs::msg::PointField::FLOAT32,
    "y", 1, sensor_msgs::msg::PointField::FLOAT32,
    "z", 1, sensor_msgs::msg::PointField::FLOAT32,
    "intensity", 1, sensor_msgs::msg::PointField::FLOAT32,
    "index", 1, sensor_msgs::msg::PointField::UINT8);

  // 关键：必须用 resize，不要用 reserve
  output_modifier.resize(input_point_num);

  bool has_intensity = std::any_of(
    input_ptr->fields.begin(),
    input_ptr->fields.end(),
    [](const auto & field) { return field.name == "intensity"; });

  sensor_msgs::PointCloud2Iterator<float> in_it_x(*input_ptr, "x");
  sensor_msgs::PointCloud2Iterator<float> in_it_y(*input_ptr, "y");
  sensor_msgs::PointCloud2Iterator<float> in_it_z(*input_ptr, "z");

  sensor_msgs::PointCloud2Iterator<float> out_it_x(*output_ptr, "x");
  sensor_msgs::PointCloud2Iterator<float> out_it_y(*output_ptr, "y");
  sensor_msgs::PointCloud2Iterator<float> out_it_z(*output_ptr, "z");
  sensor_msgs::PointCloud2Iterator<float> out_it_intensity(*output_ptr, "intensity");
  sensor_msgs::PointCloud2Iterator<uint8_t> out_it_index(*output_ptr, "index");

  if (has_intensity) {
    // 注意：这里按 FLOAT32 读取 intensity。
    // 你的输出字段里 intensity 是 FLOAT32。
    sensor_msgs::PointCloud2Iterator<float> in_it_intensity(*input_ptr, "intensity");

    for (; in_it_x != in_it_x.end();
         ++in_it_x, ++in_it_y, ++in_it_z, ++in_it_intensity,
         ++out_it_x, ++out_it_y, ++out_it_z, ++out_it_intensity, ++out_it_index) {
      if (angle_limit_lidar_index_ >= 0 && topic_index == angle_limit_lidar_index_) {
        if (is_in_side_lidar_area(*in_it_x, *in_it_y)) {
          continue;
        }
      }

      *out_it_x = *in_it_x;
      *out_it_y = *in_it_y;
      *out_it_z = *in_it_z;
      *out_it_intensity = *in_it_intensity;
      *out_it_index = topic_index;
    }
  } else {
    for (; in_it_x != in_it_x.end();
         ++in_it_x, ++in_it_y, ++in_it_z,
         ++out_it_x, ++out_it_y, ++out_it_z, ++out_it_intensity, ++out_it_index) {
      if (angle_limit_lidar_index_ >= 0 && topic_index == angle_limit_lidar_index_) {
        if (is_in_side_lidar_area(*in_it_x, *in_it_y)) {
          continue;
        }
      }

      *out_it_x = *in_it_x;
      *out_it_y = *in_it_y;
      *out_it_z = *in_it_z;
      *out_it_intensity = 0.0f;
      *out_it_index = topic_index;
    }
  }

  // 手动修正 PointCloud2 布局信息
  output_ptr->height = 1;
  output_ptr->width = static_cast<uint32_t>(input_point_num);
  output_ptr->row_step = output_ptr->point_step * output_ptr->width;

  const size_t expected_data_size =
    static_cast<size_t>(output_ptr->width) *
    static_cast<size_t>(output_ptr->point_step);

  if (output_ptr->data.size() != expected_data_size) {
    RCLCPP_WARN(
      this->get_logger(),
      "Converted PointCloud2 data size mismatch: width=%u, point_step=%u, expected_data_size=%zu, actual_data_size=%zu",
      output_ptr->width,
      output_ptr->point_step,
      expected_data_size,
      output_ptr->data.size());
  }
}

PointCloudOffsetConcatenationComponent::MergeResult
PointCloudOffsetConcatenationComponent::try_merge_current_main_point_cloud(
  std::vector<PointCloudOffsetConcatenationComponent::MatchedRawCloud> & matched_clouds)
{
  matched_clouds.clear();
  matched_clouds.reserve(input_topics_.size());

  auto & main_clouds = points_buff_[main_topic_];
  auto & main_stamps = points_stamp_buff_[main_topic_];
  if (main_clouds.empty() || main_stamps.empty()) {
    return MergeResult::Waiting;
  }

  const auto & main_cloud = main_clouds.front();
  const auto main_stamp_msec = main_stamps.front();

  matched_clouds.emplace_back(main_topic_, main_cloud);
  points_[main_topic_] = main_cloud;
  points_stamp_[main_topic_] = main_stamp_msec;

  bool all_unmatched_topics_have_passed_main_window = true;

  for (const auto & topic : input_topics_) {
    if (topic == main_topic_) {
      continue;
    }

    const auto & stamps = points_stamp_buff_[topic];
    const auto idx = lookup_index(stamps, main_stamp_msec);
    if (idx == -1) {
      if (stamps.empty() || stamps.back() <= main_stamp_msec + time_tolerance_msec_) {
        all_unmatched_topics_have_passed_main_window = false;
      }
      continue;
    }

    const auto selected_index = static_cast<size_t>(idx);
    points_[topic] = points_buff_[topic][selected_index];
    points_stamp_[topic] = points_stamp_buff_[topic][selected_index];
    matched_clouds.emplace_back(topic, points_buff_[topic][selected_index]);
  }

  if (matched_clouds.size() < min_topics_to_publish_) {
    const bool newer_main_is_waiting = main_stamps.size() > 1;
    if (!newer_main_is_waiting && !all_unmatched_topics_have_passed_main_window) {
      return MergeResult::Waiting;
    }

    RCLCPP_DEBUG(
      this->get_logger(),
      "Dropping main pointcloud at %f msec: matched %zu topics, need at least %zu.",
      main_stamp_msec, matched_clouds.size(), min_topics_to_publish_);
    ++match_drop_count_;
    main_clouds.erase(main_clouds.begin());
    main_stamps.erase(main_stamps.begin());
    prune_old_point_clouds(main_stamp_msec);
    matched_clouds.clear();
    return MergeResult::Dropped;
  }

  RCLCPP_DEBUG(
    this->get_logger(),
    "Publishing partial fusion at main stamp %f msec with %zu/%zu topics.",
    main_stamp_msec, matched_clouds.size(), input_topics_.size());
  ++matched_main_count_;

  main_clouds.erase(main_clouds.begin());
  main_stamps.erase(main_stamps.begin());
  prune_old_point_clouds(main_stamp_msec);
  return MergeResult::Published;
}

void PointCloudOffsetConcatenationComponent::prune_old_point_clouds(const double main_stamp_msec)
{
  for (const auto & topic : input_topics_) {
    if (topic == main_topic_) {
      continue;
    }

    auto & clouds = points_buff_[topic];
    auto & stamps = points_stamp_buff_[topic];

    while (!stamps.empty() && stamps.front() < main_stamp_msec - time_tolerance_msec_) {
      clouds.erase(clouds.begin());
      stamps.erase(stamps.begin());
    }
  }
}

void PointCloudOffsetConcatenationComponent::enqueue_processing_tasks(
  std::vector<std::vector<MatchedRawCloud>> && raw_clouds_to_process)
{
  if (raw_clouds_to_process.empty()) {
    return;
  }

  {
    std::lock_guard<std::mutex> lock(processing_mutex_);
    for (auto & raw_clouds : raw_clouds_to_process) {
      processing_queue_.push_back(std::move(raw_clouds));
      while (processing_queue_.size() > maximum_processing_queue_size_) {
        processing_queue_.pop_front();
        ++processing_queue_drop_count_;
      }
    }
  }

  processing_cv_.notify_one();
}

void PointCloudOffsetConcatenationComponent::processing_worker_loop()
{
  while (true) {
    std::vector<MatchedRawCloud> raw_clouds;

    {
      std::unique_lock<std::mutex> lock(processing_mutex_);
      processing_cv_.wait(lock, [this] {
        return stop_processing_worker_ || !processing_queue_.empty();
      });

      if (stop_processing_worker_ && processing_queue_.empty()) {
        break;
      }

      raw_clouds = std::move(processing_queue_.front());
      processing_queue_.pop_front();
    }

    process_and_publish_clouds(raw_clouds);
  }
}

void PointCloudOffsetConcatenationComponent::process_and_publish_clouds(
  const std::vector<MatchedRawCloud> & raw_clouds)
{
  if (raw_clouds.empty()) {
    return;
  }

  const auto process_start = std::chrono::steady_clock::now();
  std::vector<sensor_msgs::msg::PointCloud2::SharedPtr> matched_clouds(raw_clouds.size());
  bool should_publish = true;

  if (parallelize_transform_ && raw_clouds.size() > 1) {
    std::vector<std::future<sensor_msgs::msg::PointCloud2::SharedPtr>> futures;
    futures.reserve(raw_clouds.size());

    for (const auto & matched_raw_cloud : raw_clouds) {
      futures.push_back(std::async(std::launch::async, [this, matched_raw_cloud] {
        const auto topic_index = get_topic_index(matched_raw_cloud.first);
        if (topic_index == -1) {
          return sensor_msgs::msg::PointCloud2::SharedPtr{};
        }

        return transformAndConvertCloudByTopic(
          matched_raw_cloud.second, matched_raw_cloud.first, static_cast<uint8_t>(topic_index));
      }));
    }

    for (size_t i = 0; i < futures.size(); ++i) {
      matched_clouds[i] = futures[i].get();
      if (!matched_clouds[i] || matched_clouds[i]->width == 0) {
        should_publish = false;
      }
    }
  } else {
    for (size_t i = 0; i < raw_clouds.size(); ++i) {
      const auto & matched_topic = raw_clouds[i].first;
      const auto & raw_cloud = raw_clouds[i].second;

      const auto topic_index = get_topic_index(matched_topic);
      if (topic_index == -1) {
        should_publish = false;
        break;
      }

      matched_clouds[i] = transformAndConvertCloudByTopic(
        raw_cloud, matched_topic, static_cast<uint8_t>(topic_index));

      if (!matched_clouds[i] || matched_clouds[i]->width == 0) {
        should_publish = false;
        break;
      }
    }
  }

  if (should_publish) {
    publish(matched_clouds);
    ++published_frame_count_;
  } else {
    ++post_filter_skip_count_;
  }

  ++processed_frame_count_;
  const auto process_end = std::chrono::steady_clock::now();
  const auto processing_ms = static_cast<uint64_t>(
    std::chrono::duration_cast<std::chrono::milliseconds>(process_end - process_start).count());
  last_processing_ms_ = processing_ms;

  auto current_max_ms = max_processing_ms_.load();
  while (processing_ms > current_max_ms &&
         !max_processing_ms_.compare_exchange_weak(current_max_ms, processing_ms)) {
  }
}

void PointCloudOffsetConcatenationComponent::log_performance_debug()
{
  if (!enable_performance_debug_) {
    return;
  }

  const auto now = std::chrono::steady_clock::now();
  if (now - last_performance_log_time_ < std::chrono::seconds(2)) {
    return;
  }
  last_performance_log_time_ = now;

  RCLCPP_INFO(
    get_logger(),
    "perf: input=%lu main=%lu matched=%lu match_drop=%lu queue_drop=%lu processed=%lu "
    "published=%lu post_filter_skip=%lu last_process_ms=%lu max_process_ms=%lu",
    input_callback_count_.load(),
    main_callback_count_.load(),
    matched_main_count_.load(),
    match_drop_count_.load(),
    processing_queue_drop_count_.load(),
    processed_frame_count_.load(),
    published_frame_count_.load(),
    post_filter_skip_count_.load(),
    last_processing_ms_.load(),
    max_processing_ms_.load());
}

int PointCloudOffsetConcatenationComponent::lookup_index(
  const std::vector<double> & stamp_buff, const double stamp)
{
  double min_offset_msec = std::numeric_limits<double>::max();
  int min_offset_index = -1;

  for (size_t index = 0; index < stamp_buff.size(); ++index) {
    double offset_msec = std::abs(stamp_buff[index] - stamp);

    if (offset_msec <= time_tolerance_msec_ && offset_msec < min_offset_msec) {
      min_offset_msec = offset_msec;
      min_offset_index = index;
    }
  }

  return min_offset_index;
}

void PointCloudOffsetConcatenationComponent::cloud_callback(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr & input_ptr, const std::string & topic)
{
  ++input_callback_count_;
  if (topic == main_topic_) {
    ++main_callback_count_;
  }

  const size_t input_point_num =
    static_cast<size_t>(input_ptr->width) * static_cast<size_t>(input_ptr->height);

  if (input_point_num == 0) {
    RCLCPP_WARN(
      this->get_logger(),
      "Received an empty pointcloud message from topic: %s",
      topic.c_str());
    return;
  }

  auto points_stamp_msec =
    input_ptr->header.stamp.sec * 1e3 + input_ptr->header.stamp.nanosec / 1e6;

  RCLCPP_DEBUG(
    get_logger(),
    "Received a pointcloud message from topic: %s at %f. Point num is %zu",
    topic.c_str(),
    points_stamp_msec,
    input_point_num);

  std::vector<std::vector<MatchedRawCloud>> raw_clouds_to_process;

  {
    std::lock_guard<std::mutex> lock(mutex_);

    const auto corrected_stamp_msec = points_stamp_msec + offset_map_msec_[topic];

    points_buff_[topic].push_back(input_ptr);
    points_stamp_buff_[topic].push_back(corrected_stamp_msec);

    while (points_buff_[topic].size() > maximum_buffer_size_) {
      points_buff_[topic].erase(points_buff_[topic].begin());
      points_stamp_buff_[topic].erase(points_stamp_buff_[topic].begin());
    }

    if (topic == main_topic_) {
      while (true) {
        std::vector<MatchedRawCloud> matched_raw_clouds;
        const auto merge_result = try_merge_current_main_point_cloud(matched_raw_clouds);

        if (merge_result == MergeResult::Published) {
          raw_clouds_to_process.push_back(std::move(matched_raw_clouds));
          continue;
        }

        if (merge_result == MergeResult::Dropped) {
          continue;
        }

        break;
      }
    }
  }

  enqueue_processing_tasks(std::move(raw_clouds_to_process));
  log_performance_debug();
}
}  // namespace pointcloud_concatenate

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(pointcloud_concatenate::PointCloudOffsetConcatenationComponent)
