/***********************************************************
 *                                                         *
 * Copyright (c)                                           *
 *                                                         *
 * The Verifiable & Control-Theoretic Robotics (VECTR) Lab *
 * University of California, Los Angeles                   *
 *                                                         *
 * Authors: Kenny J. Chen, Ryan Nemiroff, Brett T. Lopez   *
 * Contact: {kennyjchen, ryguyn, btlopez}@ucla.edu         *
 *                                                         *
 ***********************************************************/

#include "dlio/map.h"
#include "dlio/utils.h"

#include <chrono>

dlio::MapNode::MapNode(): Node("dlio_map_node") {

  this->getParams();

  this->keyframe_cb_group = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto keyframe_sub_opt = rclcpp::SubscriptionOptions();
  keyframe_sub_opt.callback_group = this->keyframe_cb_group;
  this->keyframe_sub = this->create_subscription<sensor_msgs::msg::PointCloud2>("keyframes", 10,
      std::bind(&dlio::MapNode::callbackKeyframe, this, std::placeholders::_1), keyframe_sub_opt);

  this->map_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("map", 100);

  this->save_pcd_cb_group = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  this->save_pcd_srv = this->create_service<direct_lidar_inertial_odometry::srv::SavePCD>("save_pcd",
      std::bind(&dlio::MapNode::savePCD, this, std::placeholders::_1, std::placeholders::_2), rmw_qos_profile_services_default, this->save_pcd_cb_group);

  this->dlio_map = std::make_shared<pcl::PointCloud<PointType>>();
  this->map_publish_timer = this->create_wall_timer(
      std::chrono::milliseconds(1000),
      std::bind(&dlio::MapNode::publishMap, this));

  pcl::console::setVerbosityLevel(pcl::console::L_ERROR);

}

dlio::MapNode::~MapNode() {}

void dlio::MapNode::getParams() {

  this->declare_parameter<std::string>("odom/odom_frame", "odom");
  this->declare_parameter<double>("map/sparse/leafSize", 0.5);
  this->declare_parameter<double>("save_pcd/disable_voxel_below", 0.001);
  this->declare_parameter<bool>("save_pcd/save_original", true);
  this->declare_parameter<bool>("save_pcd/save_colored", true);
  this->declare_parameter<std::string>("save_pcd/colored_suffix", "_colored");
  this->declare_parameter<std::string>("save_pcd/color_mode", "height_rainbow");
  this->declare_parameter<bool>("save_pcd/use_auto_z_range", true);
  this->declare_parameter<double>("save_pcd/color_min_z", -0.5);
  this->declare_parameter<double>("save_pcd/color_max_z", 3.0);
  this->declare_parameter<double>("save_pcd/auto_z_percentile_low", 1.0);
  this->declare_parameter<double>("save_pcd/auto_z_percentile_high", 99.0);
  this->declare_parameter<bool>("save_pcd/binary_compressed", true);

  this->get_parameter("odom/odom_frame", this->odom_frame);
  this->get_parameter("map/sparse/leafSize", this->leaf_size_);

  double disable_voxel_below = 0.001;
  double color_min_z = -0.5;
  double color_max_z = 3.0;
  double auto_z_percentile_low = 1.0;
  double auto_z_percentile_high = 99.0;

  this->get_parameter("save_pcd/disable_voxel_below", disable_voxel_below);
  this->get_parameter("save_pcd/save_original", this->save_pcd_options_.save_original);
  this->get_parameter("save_pcd/save_colored", this->save_pcd_options_.save_colored);
  this->get_parameter("save_pcd/colored_suffix", this->save_pcd_options_.colored_suffix);
  this->get_parameter("save_pcd/color_mode", this->save_pcd_options_.color_mode);
  this->get_parameter("save_pcd/use_auto_z_range", this->save_pcd_options_.use_auto_z_range);
  this->get_parameter("save_pcd/color_min_z", color_min_z);
  this->get_parameter("save_pcd/color_max_z", color_max_z);
  this->get_parameter("save_pcd/auto_z_percentile_low", auto_z_percentile_low);
  this->get_parameter("save_pcd/auto_z_percentile_high", auto_z_percentile_high);
  this->get_parameter("save_pcd/binary_compressed", this->save_pcd_options_.binary_compressed);

  this->save_pcd_options_.disable_voxel_below = static_cast<float>(disable_voxel_below);
  this->save_pcd_options_.color_min_z = static_cast<float>(color_min_z);
  this->save_pcd_options_.color_max_z = static_cast<float>(color_max_z);
  this->save_pcd_options_.auto_z_percentile_low = static_cast<float>(auto_z_percentile_low);
  this->save_pcd_options_.auto_z_percentile_high = static_cast<float>(auto_z_percentile_high);
}

void dlio::MapNode::start() {
}

void dlio::MapNode::callbackKeyframe(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& keyframe) {

  // convert scan to pcl format
  pcl::PointCloud<PointType>::Ptr keyframe_pcl = std::make_shared<pcl::PointCloud<PointType>>();
  pcl::fromROSMsg(*keyframe, *keyframe_pcl);

  // voxel filter
  this->voxelgrid.setLeafSize(this->leaf_size_, this->leaf_size_, this->leaf_size_);
  this->voxelgrid.setInputCloud(keyframe_pcl);
  this->voxelgrid.filter(*keyframe_pcl);

  std::size_t map_points = 0;
  {
    std::lock_guard<std::mutex> lock(this->map_mutex);
    // save filtered keyframe to map for rviz
    *this->dlio_map += *keyframe_pcl;
    map_points = this->dlio_map->points.size();
  }

  RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
    "DLIO map received keyframe: keyframe_points=%zu map_points=%zu frame=%s",
    keyframe_pcl->points.size(), map_points, this->odom_frame.c_str());

  this->publishMap();
}

void dlio::MapNode::publishMap() {

  pcl::PointCloud<PointType>::Ptr map_copy = std::make_shared<pcl::PointCloud<PointType>>();
  {
    std::lock_guard<std::mutex> lock(this->map_mutex);
    if (!this->dlio_map || this->dlio_map->points.empty()) {
      return;
    }
    *map_copy = *this->dlio_map;
  }

  if (map_copy->points.empty()) {
    return;
  }

  sensor_msgs::msg::PointCloud2 map_ros;
  pcl::toROSMsg(*map_copy, map_ros);
  map_ros.header.stamp = this->now();
  map_ros.header.frame_id = this->odom_frame;
  this->map_pub->publish(map_ros);
}

void dlio::MapNode::savePCD(std::shared_ptr<direct_lidar_inertial_odometry::srv::SavePCD::Request> req,
                            std::shared_ptr<direct_lidar_inertial_odometry::srv::SavePCD::Response> res) {

  res->success = false;

  try {
    pcl::PointCloud<PointType>::Ptr map_copy = std::make_shared<pcl::PointCloud<PointType>>();
    {
      std::lock_guard<std::mutex> lock(this->map_mutex);
      if (!this->dlio_map || this->dlio_map->points.empty()) {
        RCLCPP_ERROR(this->get_logger(), "[SavePCD] failed: raw DLIO map cloud is empty");
        return;
      }
      *map_copy = *this->dlio_map;
    }

    RCLCPP_INFO(
      this->get_logger(),
      "[SavePCD] raw /map save requested: leaf_size=%.6f save_path='%s' "
      "save_original=%d save_colored=%d color_mode=%s",
      req->leaf_size,
      req->save_path.c_str(),
      this->save_pcd_options_.save_original,
      this->save_pcd_options_.save_colored,
      this->save_pcd_options_.color_mode.c_str());

    const auto result = dlio::pcd_save::savePointCloudPair(
      *map_copy,
      req->leaf_size,
      req->save_path,
      this->save_pcd_options_,
      "dlio_map.pcd",
      this->get_logger());
    res->success = result.success;

  } catch (const std::exception& e) {
    RCLCPP_ERROR(this->get_logger(), "[SavePCD] failed with exception: %s", e.what());
    res->success = false;
  } catch (...) {
    RCLCPP_ERROR(this->get_logger(), "[SavePCD] failed with unknown exception.");
    res->success = false;
  }
}
