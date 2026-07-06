#ifndef POINTCLOUD_CONCATENATE__OFFSET_CONCATENATE_POINTCLOUDS_HPP_
#define POINTCLOUD_CONCATENATE__OFFSET_CONCATENATE_POINTCLOUDS_HPP_

#pragma once

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

// Eigen
#include <Eigen/Geometry>

// ROS includes
#include <point_cloud_msg_wrapper/point_cloud_msg_wrapper.hpp>

#include <pcl/point_types.h>

#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace pointcloud_concatenate
{
using point_cloud_msg_wrapper::PointCloud2Modifier;

template <class T>
bool float_eq(const T a, const T b, const T eps = 10e-6)
{
  return std::fabs(a - b) < eps;
}

struct PointXYZIWithIndex
{
  float x{0.0F};
  float y{0.0F};
  float z{0.0F};
  float intensity{0.0F};
  uint8_t index{0U};

  friend bool operator==(const PointXYZIWithIndex & p1, const PointXYZIWithIndex & p2) noexcept
  {
    return float_eq<float>(p1.x, p2.x) && float_eq<float>(p1.y, p2.y) &&
           float_eq<float>(p1.z, p2.z) && float_eq<float>(p1.intensity, p2.intensity) &&
           p1.index == p2.index;
  }
};

class PointCloudOffsetConcatenationComponent : public rclcpp::Node
{
public:
  typedef sensor_msgs::msg::PointCloud2 PointCloud2;

  explicit PointCloudOffsetConcatenationComponent(const rclcpp::NodeOptions & node_options);

  PointCloudOffsetConcatenationComponent(const rclcpp::NodeOptions & node_options, int queue_size);

  ~PointCloudOffsetConcatenationComponent() override;

private:
  enum class MergeResult
  {
    Published,
    Waiting,
    Dropped,
  };

  using RawPointCloudPtr = sensor_msgs::msg::PointCloud2::ConstSharedPtr;
  using MatchedRawCloud = std::pair<std::string, RawPointCloudPtr>;

  /** \brief The output PointCloud publisher. */
  rclcpp::Publisher<PointCloud2>::SharedPtr pub_output_;

  /** \brief Delay Compensated PointCloud publisher */
  std::map<std::string, rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr>
    transformed_raw_pc_publisher_map_;

  /** \brief The maximum number of messages that we can store in the queue. */
  int maximum_queue_size_ = 10;
  size_t maximum_buffer_size_ = 10;

  /** \brief Time tolerance (ms) for matching frames across topics. */
  double time_tolerance_msec_ = 110.0;

  /** \brief Minimum number of input topics required to publish a partial fusion. */
  size_t min_topics_to_publish_ = 2;

  /** \brief Optional voxel filter settings. */
  bool enable_voxel_filter_ = false;
  double voxel_leaf_size_ = 0.05;

  /** \brief Keep subscriber callbacks light by moving heavy cloud processing to a worker. */
  size_t maximum_processing_queue_size_ = 1;
  bool parallelize_transform_ = true;
  bool enable_performance_debug_ = false;
  bool use_reliable_output_qos_ = false;
  int output_qos_depth_ = 10;
  std::deque<std::vector<MatchedRawCloud>> processing_queue_;
  std::mutex processing_mutex_;
  std::condition_variable processing_cv_;
  std::thread processing_worker_;
  bool stop_processing_worker_ = false;

  std::atomic<uint64_t> input_callback_count_{0};
  std::atomic<uint64_t> main_callback_count_{0};
  std::atomic<uint64_t> matched_main_count_{0};
  std::atomic<uint64_t> match_drop_count_{0};
  std::atomic<uint64_t> processing_queue_drop_count_{0};
  std::atomic<uint64_t> processed_frame_count_{0};
  std::atomic<uint64_t> published_frame_count_{0};
  std::atomic<uint64_t> post_filter_skip_count_{0};
  std::atomic<uint64_t> last_processing_ms_{0};
  std::atomic<uint64_t> max_processing_ms_{0};
  std::chrono::steady_clock::time_point last_performance_log_time_{std::chrono::steady_clock::now()};

  /** \brief Crop box in output_frame_ coordinates, applied before voxel filtering. */
  bool enable_crop_filter_ = false;
  std::vector<double> crop_filter_min_xyz_{-80.0, -40.0, -5.0};
  std::vector<double> crop_filter_max_xyz_{120.0, 40.0, 5.0};

  /** \brief Ego vehicle box filter in output_frame_ coordinates. */
  bool enable_ego_vehicle_filter_ = true;
  std::vector<double> ego_vehicle_filter_min_xyz_{-2.5, -1.2, -2.0};
  std::vector<double> ego_vehicle_filter_max_xyz_{3.5, 1.2, 0.5};

  /** \brief A vector of subscriber. */
  std::vector<rclcpp::Subscription<PointCloud2>::SharedPtr> filters_;

  /** \brief Reentrant group so multiple input subscriptions can be processed by component_container_mt. */
  rclcpp::CallbackGroup::SharedPtr input_callback_group_;

  /** \brief Output TF frame. In this modified version, all clouds are transformed to this frame by topic-fixed transforms. */
  std::string output_frame_;

  /** \brief Input point cloud topics. */
  std::vector<std::string> input_topics_;

  /** \brief Topic used as the synchronization reference. */
  std::string main_topic_;

  std::map<std::string, RawPointCloudPtr> points_;
  std::map<std::string, double> points_stamp_;
  std::map<std::string, std::vector<RawPointCloudPtr>> points_buff_;
  std::map<std::string, std::vector<double>> points_stamp_buff_;

  std::mutex mutex_;

  std::vector<double> input_offset_msec_;
  std::map<std::string, double> offset_map_msec_;
  int8_t angle_limit_lidar_index_;
  std::vector<double> angle_range_;

  /**
   * topic_fixed_tf_map_:
   *
   * key   = topic name
   * value = T_output_lidar
   *
   * Meaning:
   *   p_output = T_output_lidar * p_lidar
   *
   * For your case:
   *   output frame = frame of /ouster/points
   *   p_ouster = T_ouster_lidar * p_lidar
   */
  std::map<std::string, Eigen::Affine3f> topic_fixed_tf_map_;

  void initTopicFixedTransforms(const std::vector<double> & topic_transform_xyzrpy);

  sensor_msgs::msg::PointCloud2::SharedPtr transformPointCloudByTopic(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr & input_ptr, const std::string & topic);

  int8_t get_topic_index(const std::string & topic_name) const;

  sensor_msgs::msg::PointCloud2::SharedPtr transformAndConvertCloudByTopic(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr & input_ptr,
    const std::string & topic, const uint8_t topic_index);

  void combineClouds(
    const std::vector<sensor_msgs::msg::PointCloud2::SharedPtr> & clouds,
    std::unique_ptr<sensor_msgs::msg::PointCloud2> & concat_cloud_ptr);
  void publish(const std::vector<sensor_msgs::msg::PointCloud2::SharedPtr> & clouds);

  bool is_in_side_lidar_area(const float x, const float y) const;
  bool is_in_crop_filter_box(const float x, const float y, const float z) const;
  bool is_in_ego_vehicle_filter_box(const float x, const float y, const float z) const;

  void convertToXYZIICloud(
    const sensor_msgs::msg::PointCloud2::SharedPtr & input_ptr,
    sensor_msgs::msg::PointCloud2::SharedPtr & output_ptr, const uint8_t topic_index);

  MergeResult try_merge_current_main_point_cloud(std::vector<MatchedRawCloud> & matched_clouds);
  void prune_old_point_clouds(const double main_stamp_msec);
  int lookup_index(const std::vector<double> & stamp_buff, const double stamp);
  void enqueue_processing_tasks(std::vector<std::vector<MatchedRawCloud>> && raw_clouds_to_process);
  void processing_worker_loop();
  void process_and_publish_clouds(const std::vector<MatchedRawCloud> & raw_clouds);
  void log_performance_debug();

  void cloud_callback(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr & input_ptr, const std::string & topic);
};

LIDAR_UTILS__DEFINE_FIELD_GENERATOR_FOR_MEMBER(index);

using PointXYZIWithIndexGenerator = std::tuple<
  point_cloud_msg_wrapper::field_x_generator, point_cloud_msg_wrapper::field_y_generator,
  point_cloud_msg_wrapper::field_z_generator, point_cloud_msg_wrapper::field_intensity_generator,
  point_cloud_msg_wrapper::field_id_generator>;

}  // namespace pointcloud_concatenate

POINT_CLOUD_REGISTER_POINT_STRUCT(
  pointcloud_concatenate::PointXYZIWithIndex,
  (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)(uint8_t, index, index))

#endif  // POINTCLOUD_CONCATENATE__OFFSET_CONCATENATE_POINTCLOUDS_HPP_
