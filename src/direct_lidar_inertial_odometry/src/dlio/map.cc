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
#include <filesystem>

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

  this->get_parameter("odom/odom_frame", this->odom_frame);
  this->get_parameter("map/sparse/leafSize", this->leaf_size_);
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
    const float leaf_size = req->leaf_size;
    const std::string save_path = req->save_path;

    RCLCPP_INFO(this->get_logger(),
      "SavePCD requested: leaf_size=%.4f save_path='%s'",
      leaf_size, save_path.c_str());

    if (leaf_size <= 0.0f) {
      RCLCPP_ERROR(this->get_logger(),
        "Cannot save PCD: leaf_size must be > 0, got %.4f", leaf_size);
      return;
    }

    if (save_path.empty()) {
      RCLCPP_ERROR(this->get_logger(), "Cannot save PCD: save_path is empty.");
      return;
    }

    pcl::PointCloud<PointType>::Ptr map_copy = std::make_shared<pcl::PointCloud<PointType>>();
    {
      std::lock_guard<std::mutex> lock(this->map_mutex);
      if (!this->dlio_map || this->dlio_map->points.empty()) {
        RCLCPP_ERROR(this->get_logger(), "Cannot save PCD: map cloud is empty.");
        return;
      }
      *map_copy = *this->dlio_map;
    }

    RCLCPP_INFO(this->get_logger(),
      "SavePCD input map points: %zu width=%u height=%u",
      map_copy->points.size(), map_copy->width, map_copy->height);

    namespace fs = std::filesystem;
    fs::path output_path(save_path);

    if (output_path.extension() != ".pcd") {
      output_path /= "dlio_map.pcd";
      RCLCPP_WARN(this->get_logger(),
        "save_path does not end with .pcd; using legacy output path '%s'.",
        output_path.string().c_str());
    }

    const fs::path parent_path = output_path.parent_path();
    if (!parent_path.empty() && !fs::exists(parent_path)) {
      RCLCPP_INFO(this->get_logger(),
        "SavePCD parent directory does not exist. Creating: '%s'",
        parent_path.string().c_str());
      fs::create_directories(parent_path);
    }

    if (!parent_path.empty() && !fs::is_directory(parent_path)) {
      RCLCPP_ERROR(this->get_logger(),
        "Cannot save PCD: parent path is not a directory: '%s'",
        parent_path.string().c_str());
      return;
    }

    pcl::PointCloud<PointType>::Ptr filtered_cloud = std::make_shared<pcl::PointCloud<PointType>>();
    pcl::VoxelGrid<PointType> vg;
    vg.setLeafSize(leaf_size, leaf_size, leaf_size);
    vg.setInputCloud(map_copy);
    vg.filter(*filtered_cloud);

    RCLCPP_INFO(this->get_logger(),
      "SavePCD filtered map points: %zu width=%u height=%u output='%s'",
      filtered_cloud->points.size(), filtered_cloud->width, filtered_cloud->height,
      output_path.string().c_str());

    if (filtered_cloud->points.empty()) {
      RCLCPP_ERROR(this->get_logger(), "Cannot save PCD: filtered cloud is empty.");
      return;
    }

    const int ret = pcl::io::savePCDFileBinary(output_path.string(), *filtered_cloud);
    if (ret != 0) {
      RCLCPP_ERROR(this->get_logger(),
        "Failed to write PCD file '%s'. PCL return code: %d",
        output_path.string().c_str(), ret);
      return;
    }

    RCLCPP_INFO(this->get_logger(),
      "SavePCD succeeded: wrote %zu points to '%s'",
      filtered_cloud->points.size(), output_path.string().c_str());
    res->success = true;

  } catch (const std::exception& e) {
    RCLCPP_ERROR(this->get_logger(), "SavePCD failed with exception: %s", e.what());
    res->success = false;
  } catch (...) {
    RCLCPP_ERROR(this->get_logger(), "SavePCD failed with unknown exception.");
    res->success = false;
  }
}
