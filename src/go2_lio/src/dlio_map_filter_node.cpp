#include <cmath>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>

#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>

#include <direct_lidar_inertial_odometry/srv/save_pcd.hpp>
#include <dlio/pointcloud_save_utils.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/trigger.hpp>

struct VoxelKey
{
  std::int64_t x;
  std::int64_t y;
  std::int64_t z;

  bool operator==(const VoxelKey & other) const
  {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct VoxelKeyHash
{
  std::size_t operator()(const VoxelKey & key) const
  {
    const auto hx = std::hash<std::int64_t>{}(key.x);
    const auto hy = std::hash<std::int64_t>{}(key.y);
    const auto hz = std::hash<std::int64_t>{}(key.z);
    return hx ^ (hy + 0x9e3779b97f4a7c15ULL + (hx << 6U) + (hx >> 2U)) ^
           (hz + 0x9e3779b97f4a7c15ULL + (hy << 6U) + (hy >> 2U));
  }
};

struct AccumulatedPoint
{
  pcl::PointXYZI point;
  std::uint32_t count{1};
};

class DlioMapFilterNode : public rclcpp::Node
{
public:
  DlioMapFilterNode()
  : Node("dlio_map_filter_node")
  {
    input_topic_ = declare_parameter<std::string>("input_topic", "/map");
    output_topic_ = declare_parameter<std::string>("output_topic", "/map_clean");
    save_service_name_ = declare_parameter<std::string>("save_service", "/save_map_clean_pcd");

    min_z_ = declare_parameter<double>("min_z", -0.2);
    max_z_ = declare_parameter<double>("max_z", 1.5);
    enable_z_filter_ = declare_parameter<bool>("enable_z_filter", true);

    enable_xy_filter_ = declare_parameter<bool>("enable_xy_filter", false);
    min_x_ = declare_parameter<double>("min_x", -100.0);
    max_x_ = declare_parameter<double>("max_x", 100.0);
    min_y_ = declare_parameter<double>("min_y", -100.0);
    max_y_ = declare_parameter<double>("max_y", 100.0);

    enable_robot_update_window_ = declare_parameter<bool>("enable_robot_update_window", true);
    robot_pose_topic_ = declare_parameter<std::string>("robot_pose_topic", "/dlio/odom");
    robot_update_radius_ = declare_parameter<double>("robot_update_radius", 5.0);
    robot_update_min_z_ = declare_parameter<double>("robot_update_min_z", -100.0);
    robot_update_max_z_ = declare_parameter<double>("robot_update_max_z", 100.0);
    preserve_accumulated_map_ = declare_parameter<bool>("preserve_accumulated_map", true);
    accumulated_voxel_leaf_ = declare_parameter<double>("accumulated_voxel_leaf", 0.08);
    max_accumulated_points_ = declare_parameter<int>("max_accumulated_points", 2000000);

    voxel_leaf_ = declare_parameter<double>("voxel_leaf", 0.08);
    enable_voxel_filter_ = declare_parameter<bool>("enable_voxel_filter", true);
    enable_radius_filter_ = declare_parameter<bool>("enable_radius_filter", false);
    radius_search_ = declare_parameter<double>("radius_search", 0.25);
    min_neighbors_ = declare_parameter<int>("min_neighbors", 2);

    double save_pcd_disable_voxel_below = declare_parameter<double>("save_pcd/disable_voxel_below", 0.001);
    save_pcd_options_.save_original = declare_parameter<bool>("save_pcd/save_original", true);
    save_pcd_options_.save_colored = declare_parameter<bool>("save_pcd/save_colored", true);
    save_pcd_options_.colored_suffix =
      declare_parameter<std::string>("save_pcd/colored_suffix", "_colored");
    save_pcd_options_.color_mode =
      declare_parameter<std::string>("save_pcd/color_mode", "height_rainbow");
    save_pcd_options_.use_auto_z_range =
      declare_parameter<bool>("save_pcd/use_auto_z_range", true);
    double save_pcd_color_min_z = declare_parameter<double>("save_pcd/color_min_z", -0.5);
    double save_pcd_color_max_z = declare_parameter<double>("save_pcd/color_max_z", 3.0);
    double save_pcd_auto_z_percentile_low =
      declare_parameter<double>("save_pcd/auto_z_percentile_low", 1.0);
    double save_pcd_auto_z_percentile_high =
      declare_parameter<double>("save_pcd/auto_z_percentile_high", 99.0);
    save_pcd_options_.binary_compressed =
      declare_parameter<bool>("save_pcd/binary_compressed", true);
    save_pcd_options_.disable_voxel_below = static_cast<float>(save_pcd_disable_voxel_below);
    save_pcd_options_.color_min_z = static_cast<float>(save_pcd_color_min_z);
    save_pcd_options_.color_max_z = static_cast<float>(save_pcd_color_max_z);
    save_pcd_options_.auto_z_percentile_low = static_cast<float>(save_pcd_auto_z_percentile_low);
    save_pcd_options_.auto_z_percentile_high = static_cast<float>(save_pcd_auto_z_percentile_high);

    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable();
    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic_, qos);
    subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic_,
      qos,
      std::bind(&DlioMapFilterNode::cloudCallback, this, std::placeholders::_1));
    robot_pose_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      robot_pose_topic_,
      rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
      std::bind(&DlioMapFilterNode::robotPoseCallback, this, std::placeholders::_1));

    save_service_ = create_service<direct_lidar_inertial_odometry::srv::SavePCD>(
      save_service_name_,
      std::bind(
        &DlioMapFilterNode::saveCleanPCD,
        this,
        std::placeholders::_1,
        std::placeholders::_2));
    reset_service_ = create_service<std_srvs::srv::Trigger>(
      "/reset_map_clean",
      std::bind(
        &DlioMapFilterNode::resetMapClean,
        this,
        std::placeholders::_1,
        std::placeholders::_2));

    RCLCPP_INFO(
      get_logger(),
      "DLIO map filter started: input=%s output=%s save_service=%s reset_service=/reset_map_clean "
      "z=[%.3f, %.3f] enable_z=%d xy=[%.3f, %.3f, %.3f, %.3f] enable_xy=%d "
      "enable_robot_update_window=%d robot_pose_topic=%s robot_update_radius=%.3f "
      "robot_update_z=[%.3f, %.3f] preserve_accumulated_map=%d accumulated_voxel_leaf=%.3f "
      "max_accumulated_points=%d candidate_voxel=%.3f enable_voxel=%d enable_radius=%d "
      "radius=%.3f min_neighbors=%d save_pcd_disable_voxel_below=%.6f "
      "save_original=%d save_colored=%d colored_suffix=%s color_mode=%s "
      "use_auto_z_range=%d color_z=[%.3f, %.3f] auto_z_percentile=[%.3f, %.3f] "
      "binary_compressed=%d",
      input_topic_.c_str(),
      output_topic_.c_str(),
      save_service_name_.c_str(),
      min_z_,
      max_z_,
      enable_z_filter_,
      min_x_,
      max_x_,
      min_y_,
      max_y_,
      enable_xy_filter_,
      enable_robot_update_window_,
      robot_pose_topic_.c_str(),
      robot_update_radius_,
      robot_update_min_z_,
      robot_update_max_z_,
      preserve_accumulated_map_,
      accumulated_voxel_leaf_,
      max_accumulated_points_,
      voxel_leaf_,
      enable_voxel_filter_,
      enable_radius_filter_,
      radius_search_,
      min_neighbors_,
      save_pcd_options_.disable_voxel_below,
      save_pcd_options_.save_original,
      save_pcd_options_.save_colored,
      save_pcd_options_.colored_suffix.c_str(),
      save_pcd_options_.color_mode.c_str(),
      save_pcd_options_.use_auto_z_range,
      save_pcd_options_.color_min_z,
      save_pcd_options_.color_max_z,
      save_pcd_options_.auto_z_percentile_low,
      save_pcd_options_.auto_z_percentile_high,
      save_pcd_options_.binary_compressed);
  }

private:
  void robotPoseCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(robot_pose_mutex_);
    robot_x_ = msg->pose.pose.position.x;
    robot_y_ = msg->pose.pose.position.y;
    robot_z_ = msg->pose.pose.position.z;
    robot_pose_received_ = true;
  }

  VoxelKey makeVoxelKey(const pcl::PointXYZI & point) const
  {
    const double leaf = activeAccumulatedVoxelLeaf();
    return VoxelKey{
      static_cast<std::int64_t>(std::floor(point.x / leaf)),
      static_cast<std::int64_t>(std::floor(point.y / leaf)),
      static_cast<std::int64_t>(std::floor(point.z / leaf))};
  }

  double activeAccumulatedVoxelLeaf() const
  {
    if (accumulated_voxel_leaf_ > 0.0) {
      return accumulated_voxel_leaf_;
    }
    if (voxel_leaf_ > 0.0) {
      return voxel_leaf_;
    }
    return 0.08;
  }

  void mergeCandidateIntoAccumulated(
    const pcl::PointCloud<pcl::PointXYZI> & candidate,
    std::size_t & added_count,
    std::size_t & updated_count,
    std::size_t & skipped_max_count)
  {
    std::lock_guard<std::mutex> lock(accumulated_map_mutex_);

    if (!preserve_accumulated_map_) {
      accumulated_map_.clear();
    }

    for (const auto & point : candidate.points) {
      const auto key = makeVoxelKey(point);
      auto iter = accumulated_map_.find(key);
      if (iter == accumulated_map_.end()) {
        if (max_accumulated_points_ > 0 &&
          accumulated_map_.size() >= static_cast<std::size_t>(max_accumulated_points_))
        {
          ++skipped_max_count;
          continue;
        }

        accumulated_map_.emplace(key, AccumulatedPoint{point, 1U});
        ++added_count;
        continue;
      }

      auto & accumulated = iter->second;
      const auto next_count = accumulated.count < 1000000U ? accumulated.count + 1U : accumulated.count;
      const double old_weight = static_cast<double>(accumulated.count) / static_cast<double>(next_count);
      const double new_weight = 1.0 / static_cast<double>(next_count);
      accumulated.point.x = static_cast<float>(accumulated.point.x * old_weight + point.x * new_weight);
      accumulated.point.y = static_cast<float>(accumulated.point.y * old_weight + point.y * new_weight);
      accumulated.point.z = static_cast<float>(accumulated.point.z * old_weight + point.z * new_weight);
      accumulated.point.intensity =
        static_cast<float>(accumulated.point.intensity * old_weight + point.intensity * new_weight);
      accumulated.count = next_count;
      ++updated_count;
    }
  }

  pcl::PointCloud<pcl::PointXYZI>::Ptr buildAccumulatedCloud() const
  {
    pcl::PointCloud<pcl::PointXYZI>::Ptr output(new pcl::PointCloud<pcl::PointXYZI>());
    std::lock_guard<std::mutex> lock(accumulated_map_mutex_);
    output->reserve(accumulated_map_.size());
    for (const auto & item : accumulated_map_) {
      output->push_back(item.second.point);
    }
    output->width = static_cast<std::uint32_t>(output->size());
    output->height = 1;
    output->is_dense = false;
    return output;
  }

  std::size_t accumulatedSize() const
  {
    std::lock_guard<std::mutex> lock(accumulated_map_mutex_);
    return accumulated_map_.size();
  }

  void cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
  {
    pcl::PointCloud<pcl::PointXYZI>::Ptr input(new pcl::PointCloud<pcl::PointXYZI>());
    pcl::fromROSMsg(*msg, *input);

    double robot_x = 0.0;
    double robot_y = 0.0;
    double robot_z = 0.0;
    bool robot_pose_received = false;
    {
      std::lock_guard<std::mutex> lock(robot_pose_mutex_);
      robot_x = robot_x_;
      robot_y = robot_y_;
      robot_z = robot_z_;
      robot_pose_received = robot_pose_received_;
    }

    const bool allow_update = !enable_robot_update_window_ || robot_pose_received;
    if (enable_robot_update_window_ && !robot_pose_received) {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        2000,
        "robot update window enabled but no robot odom received yet: topic=%s. "
        "Accumulated /map_clean is preserved but not updated.",
        robot_pose_topic_.c_str());
    }

    pcl::PointCloud<pcl::PointXYZI>::Ptr candidate(new pcl::PointCloud<pcl::PointXYZI>());
    if (allow_update) {
      candidate->reserve(input->size());
      for (const auto & point : input->points) {
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
          continue;
        }

        if (enable_z_filter_ && (point.z < min_z_ || point.z > max_z_)) {
          continue;
        }

        if (enable_xy_filter_ &&
          (point.x < min_x_ || point.x > max_x_ || point.y < min_y_ || point.y > max_y_))
        {
          continue;
        }

        if (enable_robot_update_window_) {
          const double dist_xy = std::hypot(point.x - robot_x, point.y - robot_y);
          if (dist_xy > robot_update_radius_) {
            continue;
          }
          if (point.z < robot_update_min_z_ || point.z > robot_update_max_z_) {
            continue;
          }
        }

        candidate->push_back(point);
      }
      candidate->width = static_cast<std::uint32_t>(candidate->size());
      candidate->height = 1;
      candidate->is_dense = false;
    }

    if (enable_voxel_filter_ && voxel_leaf_ > 0.0 && !candidate->empty()) {
      pcl::PointCloud<pcl::PointXYZI>::Ptr voxel_filtered(new pcl::PointCloud<pcl::PointXYZI>());
      pcl::VoxelGrid<pcl::PointXYZI> voxel;
      voxel.setInputCloud(candidate);
      const auto leaf = static_cast<float>(voxel_leaf_);
      voxel.setLeafSize(leaf, leaf, leaf);
      voxel.filter(*voxel_filtered);
      candidate = voxel_filtered;
    }

    if (enable_radius_filter_ && radius_search_ > 0.0 && min_neighbors_ > 0 && !candidate->empty()) {
      pcl::PointCloud<pcl::PointXYZI>::Ptr radius_filtered(new pcl::PointCloud<pcl::PointXYZI>());
      pcl::RadiusOutlierRemoval<pcl::PointXYZI> radius_filter;
      radius_filter.setInputCloud(candidate);
      radius_filter.setRadiusSearch(radius_search_);
      radius_filter.setMinNeighborsInRadius(min_neighbors_);
      radius_filter.filter(*radius_filtered);
      candidate = radius_filtered;
    }

    std::size_t added_count = 0;
    std::size_t updated_count = 0;
    std::size_t skipped_max_count = 0;
    if (allow_update) {
      mergeCandidateIntoAccumulated(*candidate, added_count, updated_count, skipped_max_count);
    }

    auto output_cloud = buildAccumulatedCloud();

    sensor_msgs::msg::PointCloud2 output;
    pcl::toROSMsg(*output_cloud, output);
    output.header = msg->header;
    publisher_->publish(output);

    {
      std::lock_guard<std::mutex> lock(latest_clean_cloud_mutex_);
      *latest_clean_cloud_ = *output_cloud;
    }

    RCLCPP_INFO_THROTTLE(
      get_logger(),
      *get_clock(),
      2000,
      "map filter accumulated: input=%zu candidate=%zu added=%zu updated=%zu skipped_max=%zu "
      "accumulated=%zu output=%zu robot_odom=%d robot=[%.3f, %.3f, %.3f] "
      "robot_update_radius=%.3f enable_robot_update_window=%d preserve_accumulated_map=%d frame=%s",
      input->size(),
      candidate->size(),
      added_count,
      updated_count,
      skipped_max_count,
      accumulatedSize(),
      output_cloud->size(),
      robot_pose_received,
      robot_x,
      robot_y,
      robot_z,
      robot_update_radius_,
      enable_robot_update_window_,
      preserve_accumulated_map_,
      output.header.frame_id.c_str());
  }

  void saveCleanPCD(
    const std::shared_ptr<direct_lidar_inertial_odometry::srv::SavePCD::Request> request,
    std::shared_ptr<direct_lidar_inertial_odometry::srv::SavePCD::Response> response)
  {
    response->success = false;

    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_to_save(new pcl::PointCloud<pcl::PointXYZI>());
    {
      std::lock_guard<std::mutex> lock(latest_clean_cloud_mutex_);
      *cloud_to_save = *latest_clean_cloud_;
    }

    if (cloud_to_save->empty()) {
      RCLCPP_ERROR(
        get_logger(),
        "save clean PCD failed: no accumulated /map_clean data has been published yet");
      return;
    }

    RCLCPP_INFO(
      get_logger(),
      "[SavePCD] clean /map_clean save requested: leaf_size=%.6f save_path='%s' cached_points=%zu "
      "save_original=%d save_colored=%d color_mode=%s",
      request->leaf_size,
      request->save_path.c_str(),
      cloud_to_save->size(),
      save_pcd_options_.save_original,
      save_pcd_options_.save_colored,
      save_pcd_options_.color_mode.c_str());

    const auto result = dlio::pcd_save::savePointCloudPair(
      *cloud_to_save,
      request->leaf_size,
      request->save_path,
      save_pcd_options_,
      "map_clean.pcd",
      get_logger());

    response->success = result.success;
  }

  void resetMapClean(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> /* request */,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    {
      std::lock_guard<std::mutex> lock(accumulated_map_mutex_);
      accumulated_map_.clear();
    }
    {
      std::lock_guard<std::mutex> lock(latest_clean_cloud_mutex_);
      latest_clean_cloud_->clear();
    }

    response->success = true;
    response->message = "accumulated /map_clean cleared";
    RCLCPP_INFO(get_logger(), "reset accumulated /map_clean");
  }

  std::string input_topic_;
  std::string output_topic_;
  std::string save_service_name_;

  double min_z_;
  double max_z_;
  bool enable_z_filter_;

  bool enable_xy_filter_;
  double min_x_;
  double max_x_;
  double min_y_;
  double max_y_;

  bool enable_robot_update_window_;
  std::string robot_pose_topic_;
  double robot_update_radius_;
  double robot_update_min_z_;
  double robot_update_max_z_;
  bool preserve_accumulated_map_;
  double accumulated_voxel_leaf_;
  int max_accumulated_points_;

  double voxel_leaf_;
  bool enable_voxel_filter_;
  bool enable_radius_filter_;
  double radius_search_;
  int min_neighbors_;
  dlio::pcd_save::Options save_pcd_options_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr robot_pose_subscription_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  rclcpp::Service<direct_lidar_inertial_odometry::srv::SavePCD>::SharedPtr save_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_service_;

  pcl::PointCloud<pcl::PointXYZI>::Ptr latest_clean_cloud_{
    new pcl::PointCloud<pcl::PointXYZI>()};
  std::mutex latest_clean_cloud_mutex_;

  mutable std::mutex accumulated_map_mutex_;
  std::unordered_map<VoxelKey, AccumulatedPoint, VoxelKeyHash> accumulated_map_;

  std::mutex robot_pose_mutex_;
  bool robot_pose_received_{false};
  double robot_x_{0.0};
  double robot_y_{0.0};
  double robot_z_{0.0};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DlioMapFilterNode>());
  rclcpp::shutdown();
  return 0;
}
