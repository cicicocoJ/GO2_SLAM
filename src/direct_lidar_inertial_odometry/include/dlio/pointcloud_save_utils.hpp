#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <string>
#include <vector>

#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <rclcpp/rclcpp.hpp>

namespace dlio::pcd_save
{

struct EIGEN_ALIGN16 PointXYZIRGB
{
  PCL_ADD_POINT4D;
  float intensity{0.0F};
  PCL_ADD_RGB;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

struct Options
{
  float disable_voxel_below{0.001F};
  bool save_original{true};
  bool save_colored{true};
  std::string colored_suffix{"_colored"};
  std::string color_mode{"height_rainbow"};
  bool use_auto_z_range{true};
  float color_min_z{-0.5F};
  float color_max_z{3.0F};
  float auto_z_percentile_low{1.0F};
  float auto_z_percentile_high{99.0F};
  bool binary_compressed{true};
};

struct SaveResult
{
  bool success{false};
  std::filesystem::path original_path;
  std::filesystem::path colored_path;
  std::size_t source_points{0};
  std::size_t valid_points{0};
  std::size_t output_points{0};
  bool voxel_applied{false};
  float color_min_z{0.0F};
  float color_max_z{0.0F};
};

inline std::array<std::uint8_t, 3> hsvToRgb(float h, float s, float v)
{
  h = std::fmod(std::max(0.0F, h), 360.0F);
  s = std::clamp(s, 0.0F, 1.0F);
  v = std::clamp(v, 0.0F, 1.0F);

  const float c = v * s;
  const float x = c * (1.0F - std::fabs(std::fmod(h / 60.0F, 2.0F) - 1.0F));
  const float m = v - c;

  float rp = 0.0F;
  float gp = 0.0F;
  float bp = 0.0F;

  if (h < 60.0F) {
    rp = c;
    gp = x;
  } else if (h < 120.0F) {
    rp = x;
    gp = c;
  } else if (h < 180.0F) {
    gp = c;
    bp = x;
  } else if (h < 240.0F) {
    gp = x;
    bp = c;
  } else if (h < 300.0F) {
    rp = x;
    bp = c;
  } else {
    rp = c;
    bp = x;
  }

  return {
    static_cast<std::uint8_t>(std::round((rp + m) * 255.0F)),
    static_cast<std::uint8_t>(std::round((gp + m) * 255.0F)),
    static_cast<std::uint8_t>(std::round((bp + m) * 255.0F))};
}

inline std::array<std::uint8_t, 3> heightToRainbow(float z, float min_z, float max_z)
{
  constexpr float kMinColorRange = 1.0e-4F;
  if (!std::isfinite(z) || !std::isfinite(min_z) || !std::isfinite(max_z) ||
    (max_z - min_z) < kMinColorRange)
  {
    return {80U, 180U, 255U};
  }

  const float t = std::clamp((z - min_z) / (max_z - min_z), 0.0F, 1.0F);
  // 260 deg is blue/purple, 0 deg is red. This approximates RViz Rainbow by height.
  const float hue = (1.0F - t) * 260.0F;
  return hsvToRgb(hue, 1.0F, 1.0F);
}

inline float percentile(std::vector<float> values, float percent)
{
  if (values.empty()) {
    return 0.0F;
  }

  percent = std::clamp(percent, 0.0F, 100.0F);
  std::sort(values.begin(), values.end());
  const double rank = (static_cast<double>(percent) / 100.0) *
    static_cast<double>(values.size() - 1U);
  const auto low = static_cast<std::size_t>(std::floor(rank));
  const auto high = static_cast<std::size_t>(std::ceil(rank));
  const double weight = rank - static_cast<double>(low);
  return static_cast<float>(
    static_cast<double>(values[low]) * (1.0 - weight) +
    static_cast<double>(values[high]) * weight);
}

template<typename PointT>
pcl::PointCloud<PointT> finiteCloud(const pcl::PointCloud<PointT> & cloud)
{
  pcl::PointCloud<PointT> valid;
  valid.reserve(cloud.size());
  for (const auto & point : cloud.points) {
    if (std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z)) {
      valid.push_back(point);
    }
  }
  valid.width = static_cast<std::uint32_t>(valid.size());
  valid.height = 1U;
  valid.is_dense = false;
  return valid;
}

template<typename PointT>
pcl::PointCloud<PointT> applyOptionalVoxelFilter(
  const pcl::PointCloud<PointT> & cloud,
  float leaf_size,
  float disable_voxel_below,
  bool & voxel_applied)
{
  voxel_applied = false;
  if (leaf_size <= disable_voxel_below) {
    return cloud;
  }

  pcl::PointCloud<PointT> filtered;
  pcl::VoxelGrid<PointT> voxel;
  voxel.setInputCloud(cloud.makeShared());
  voxel.setLeafSize(leaf_size, leaf_size, leaf_size);
  voxel.filter(filtered);
  voxel_applied = true;
  return filtered;
}

template<typename PointT>
std::pair<float, float> computeHeightRange(
  const pcl::PointCloud<PointT> & cloud,
  const Options & options)
{
  std::vector<float> z_values;
  z_values.reserve(cloud.size());
  for (const auto & point : cloud.points) {
    if (std::isfinite(point.z)) {
      z_values.push_back(point.z);
    }
  }

  if (z_values.empty()) {
    return {options.color_min_z, options.color_max_z};
  }

  float min_z = options.color_min_z;
  float max_z = options.color_max_z;

  if (options.use_auto_z_range) {
    min_z = percentile(z_values, options.auto_z_percentile_low);
    max_z = percentile(z_values, options.auto_z_percentile_high);
  }

  constexpr float kMinColorRange = 1.0e-4F;
  if (!std::isfinite(min_z) || !std::isfinite(max_z) || max_z <= min_z + kMinColorRange) {
    const auto [absolute_min, absolute_max] = std::minmax_element(z_values.begin(), z_values.end());
    min_z = *absolute_min;
    max_z = *absolute_max;
  }

  if (!std::isfinite(min_z) || !std::isfinite(max_z) || max_z <= min_z + kMinColorRange) {
    min_z = options.color_min_z;
    max_z = options.color_max_z;
  }

  return {min_z, max_z};
}

template<typename PointT>
pcl::PointCloud<PointXYZIRGB> colorizeByHeight(
  const pcl::PointCloud<PointT> & cloud,
  float min_z,
  float max_z)
{
  pcl::PointCloud<PointXYZIRGB> colored;
  colored.reserve(cloud.size());
  for (const auto & point : cloud.points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      continue;
    }

    PointXYZIRGB output;
    output.x = point.x;
    output.y = point.y;
    output.z = point.z;
    output.intensity = std::isfinite(point.intensity) ? point.intensity : 0.0F;
    const auto rgb = heightToRainbow(point.z, min_z, max_z);
    output.r = rgb[0];
    output.g = rgb[1];
    output.b = rgb[2];
    output.a = 255U;
    colored.push_back(output);
  }
  colored.width = static_cast<std::uint32_t>(colored.size());
  colored.height = 1U;
  colored.is_dense = false;
  return colored;
}

inline std::filesystem::path normalizeOutputPath(
  const std::string & save_path,
  const std::string & default_filename)
{
  std::filesystem::path output_path(save_path);
  if (output_path.extension() != ".pcd") {
    output_path /= default_filename;
  }
  return output_path;
}

inline std::filesystem::path coloredOutputPath(
  const std::filesystem::path & original_path,
  const std::string & suffix)
{
  auto colored_path = original_path;
  const auto parent = colored_path.parent_path();
  const auto stem = colored_path.stem().string();
  const auto extension = colored_path.extension().string().empty() ? ".pcd" : colored_path.extension().string();
  return parent / (stem + suffix + extension);
}

inline bool ensureParentDirectory(const std::filesystem::path & output_path, rclcpp::Logger logger)
{
  const auto parent_path = output_path.parent_path();
  if (parent_path.empty()) {
    return true;
  }

  std::error_code error;
  std::filesystem::create_directories(parent_path, error);
  if (error) {
    RCLCPP_ERROR(
      logger,
      "[SavePCD] failed to create directory '%s': %s",
      parent_path.string().c_str(),
      error.message().c_str());
    return false;
  }

  if (!std::filesystem::is_directory(parent_path)) {
    RCLCPP_ERROR(
      logger,
      "[SavePCD] parent path is not a directory: '%s'",
      parent_path.string().c_str());
    return false;
  }

  return true;
}

template<typename PointT>
int saveCloudFile(
  const std::filesystem::path & path,
  const pcl::PointCloud<PointT> & cloud,
  bool binary_compressed)
{
  if (binary_compressed) {
    return pcl::io::savePCDFileBinaryCompressed(path.string(), cloud);
  }
  return pcl::io::savePCDFileBinary(path.string(), cloud);
}

template<typename PointT>
SaveResult savePointCloudPair(
  const pcl::PointCloud<PointT> & source_cloud,
  float requested_leaf_size,
  const std::string & save_path,
  const Options & options,
  const std::string & default_filename,
  rclcpp::Logger logger)
{
  const auto start_time = std::chrono::steady_clock::now();

  SaveResult result;
  result.source_points = source_cloud.size();

  if (save_path.empty()) {
    RCLCPP_ERROR(logger, "[SavePCD] failed: save_path is empty");
    return result;
  }

  if (!options.save_original && !options.save_colored) {
    RCLCPP_ERROR(logger, "[SavePCD] failed: save_original and save_colored are both false");
    return result;
  }

  const auto valid_cloud = finiteCloud(source_cloud);
  result.valid_points = valid_cloud.size();
  if (valid_cloud.empty()) {
    RCLCPP_ERROR(
      logger,
      "[SavePCD] failed: no finite points in source cloud. source_points=%zu",
      result.source_points);
    return result;
  }

  bool voxel_applied = false;
  const auto output_cloud = applyOptionalVoxelFilter(
    valid_cloud,
    requested_leaf_size,
    options.disable_voxel_below,
    voxel_applied);
  result.output_points = output_cloud.size();
  result.voxel_applied = voxel_applied;

  if (output_cloud.empty()) {
    RCLCPP_ERROR(logger, "[SavePCD] failed: output cloud is empty after filtering");
    return result;
  }

  result.original_path = normalizeOutputPath(save_path, default_filename);
  result.colored_path = coloredOutputPath(result.original_path, options.colored_suffix);

  if (!ensureParentDirectory(result.original_path, logger) ||
    !ensureParentDirectory(result.colored_path, logger))
  {
    return result;
  }

  const auto [color_min_z, color_max_z] = computeHeightRange(output_cloud, options);
  result.color_min_z = color_min_z;
  result.color_max_z = color_max_z;

  RCLCPP_INFO(
    logger,
    "[SavePCD] source points: %zu",
    result.source_points);
  RCLCPP_INFO(
    logger,
    "[SavePCD] valid points: %zu",
    result.valid_points);
  if (voxel_applied) {
    RCLCPP_INFO(
      logger,
      "[SavePCD] leaf_size=%.6f > %.6f, apply additional voxel filtering",
      requested_leaf_size,
      options.disable_voxel_below);
  } else {
    RCLCPP_INFO(
      logger,
      "[SavePCD] leaf_size=%.6f <= %.6f, skip additional voxel filtering",
      requested_leaf_size,
      options.disable_voxel_below);
  }
  RCLCPP_INFO(
    logger,
    "[SavePCD] rainbow height range: %.3f to %.3f m",
    result.color_min_z,
    result.color_max_z);
  if (options.color_mode != "height_rainbow") {
    RCLCPP_WARN(
      logger,
      "[SavePCD] unsupported color_mode='%s'; using height_rainbow",
      options.color_mode.c_str());
  }

  if (options.save_original) {
    const int ret = saveCloudFile(result.original_path, output_cloud, options.binary_compressed);
    if (ret != 0) {
      RCLCPP_ERROR(
        logger,
        "[SavePCD] failed to write original PCD '%s'. PCL return code: %d",
        result.original_path.string().c_str(),
        ret);
      return result;
    }
    RCLCPP_INFO(
      logger,
      "[SavePCD] original map saved: %s",
      result.original_path.string().c_str());
  }

  if (options.save_colored) {
    const auto colored_cloud = colorizeByHeight(output_cloud, result.color_min_z, result.color_max_z);
    const int ret = saveCloudFile(result.colored_path, colored_cloud, options.binary_compressed);
    if (ret != 0) {
      RCLCPP_ERROR(
        logger,
        "[SavePCD] failed to write colored PCD '%s'. PCL return code: %d",
        result.colored_path.string().c_str(),
        ret);
      return result;
    }
    RCLCPP_INFO(
      logger,
      "[SavePCD] colored map saved: %s",
      result.colored_path.string().c_str());
  }

  const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now() - start_time).count();

  RCLCPP_INFO(
    logger,
    "[SavePCD] saved points: %zu elapsed_ms=%ld",
    result.output_points,
    static_cast<long>(elapsed_ms));

  result.success = true;
  return result;
}

}  // namespace dlio::pcd_save

POINT_CLOUD_REGISTER_POINT_STRUCT(
  dlio::pcd_save::PointXYZIRGB,
  (float, x, x)
  (float, y, y)
  (float, z, z)
  (float, intensity, intensity)
  (float, rgb, rgb))
