// Copyright 2018, 2019 Kevin Hallenbeck, Joshua Whitley
// All rights reserved.
//
// Software License Agreement (BSD License 2.0)
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
//
// * Redistributions of source code must retain the above copyright
//   notice, this list of conditions and the following disclaimer.
// * Redistributions in binary form must reproduce the above
//   copyright notice, this list of conditions and the following
//   disclaimer in the documentation and/or other materials provided
//   with the distribution.
// * Neither the name of {copyright_holder} nor the names of its
//   contributors may be used to endorse or promote products derived
//   from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
// "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
// LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
// FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
// COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
// INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
// BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
// CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
// LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
// ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include "velodyne_laserscan/velodyne_laserscan.hpp"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <utility>

#include <rcl_interfaces/msg/floating_point_range.hpp>
#include <rcl_interfaces/msg/integer_range.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

namespace velodyne_laserscan
{
namespace
{

template<typename T>
T read(const uint8_t * at)
{
  T value;
  std::memcpy(&value, at, sizeof(T));
  return value;
}

}  // namespace

VelodyneLaserScan::VelodyneLaserScan(const rclcpp::NodeOptions & options)
: rclcpp::Node("velodyne_laserscan_node", options)
{
  rcl_interfaces::msg::ParameterDescriptor ring_desc;
  ring_desc.name = "ring";
  ring_desc.type = rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER;
  ring_desc.description = "Ring";
  rcl_interfaces::msg::IntegerRange ring_range;
  ring_range.from_value = -1;
  ring_range.to_value = 31;
  ring_desc.integer_range.push_back(ring_range);
  ring_ = declare_parameter("ring", -1, ring_desc);

  rcl_interfaces::msg::ParameterDescriptor resolution_desc;
  resolution_desc.name = "resolution";
  resolution_desc.type = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE;
  resolution_desc.description = "Resolution";
  rcl_interfaces::msg::FloatingPointRange resolution_range;
  resolution_range.from_value = 0.001;
  resolution_range.to_value = 0.05;
  resolution_desc.floating_point_range.push_back(resolution_range);
  resolution_ = declare_parameter("resolution", 0.007, resolution_desc);

  pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>("scan", 10);
  sub_ = std::make_unique<flux_wrapper::Subscription<sensor_msgs::msg::PointCloud2>>(
    *this, "velodyne_points", rclcpp::QoS(10),
    [this](const flux_wrapper::View<sensor_msgs::msg::PointCloud2> & cloud) {
      recvCallback(cloud);
    });
}

void VelodyneLaserScan::recvCallback(
  const flux_wrapper::View<sensor_msgs::msg::PointCloud2> & cloud)
{
  int offset_x = -1;
  int offset_y = -1;
  int offset_i = -1;
  int offset_r = -1;

  for (size_t i = 0; i < cloud.fields_size(); i++) {
    const auto field = cloud.field(i);
    if (field.datatype == sensor_msgs::msg::PointField::FLOAT32) {
      if (field.name == "x") {
        offset_x = field.offset;
      } else if (field.name == "y") {
        offset_y = field.offset;
      } else if (field.name == "intensity") {
        offset_i = field.offset;
      }
    } else if (field.datatype == sensor_msgs::msg::PointField::UINT16) {
      if (field.name == "ring") {
        offset_r = field.offset;
      }
    }
  }

  if ((offset_x < 0) || (offset_y < 0) || (offset_r < 0)) {
    RCLCPP_ERROR(
      this->get_logger(),
      "PointCloud2 missing one or more required fields! (x,y,ring)");
    return;
  }

  // The points are read in place: over flux they are the publisher's slot.
  const auto data = cloud.data();
  const size_t step = cloud.point_step();
  const uint8_t * const end = data.data() + (step > 0 ? data.size() / step * step : 0);

  // Latch ring count
  if (!ring_count_) {
    for (const uint8_t * point = data.data(); point != end; point += step) {
      const uint16_t r = read<uint16_t>(point + offset_r);

      if (r + 1 > ring_count_) {
        ring_count_ = r + 1;
      }
    }

    if (!ring_count_) {
      RCLCPP_ERROR(this->get_logger(), "PointCloud2 has no points");
      return;
    }
    RCLCPP_INFO(this->get_logger(), "Latched ring count of %u", ring_count_);
  }

  // Select ring to use
  uint16_t ring;

  if ((ring_ < 0) || (ring_ >= ring_count_)) {
    // Default to ring closest to being level for each known sensor
    if (ring_count_ > 32) {
      ring = 57;  // HDL-64E
    } else if (ring_count_ > 16) {
      ring = 23;  // HDL-32E
    } else {
      ring = 8;  // VLP-16
    }
  } else {
    ring = ring_;
  }

  // Construct LaserScan message
  const float kResolution = std::abs(resolution_);
  const size_t kSize = std::round(2.0 * M_PI / kResolution);
  auto scan = std::make_unique<sensor_msgs::msg::LaserScan>();
  scan->header.stamp = cloud.stamp();
  scan->header.frame_id = cloud.frame_id();
  scan->angle_increment = kResolution;
  scan->angle_min = -M_PI;
  scan->angle_max = M_PI;
  scan->range_min = 0.0;
  scan->range_max = 200.0;
  scan->time_increment = 0.0;
  scan->ranges.resize(kSize, INFINITY);
  if (offset_i >= 0) {
    scan->intensities.resize(kSize);
  }

  for (const uint8_t * point = data.data(); point != end; point += step) {
    if (read<uint16_t>(point + offset_r) != ring) {
      continue;
    }
    const float x = read<float>(point + offset_x);
    const float y = read<float>(point + offset_y);
    const int bin = (::atan2f(y, x) + static_cast<float>(M_PI)) / kResolution;

    if ((bin >= 0) && (bin < static_cast<int>(kSize))) {
      scan->ranges[bin] = ::sqrtf(x * x + y * y);
      if (offset_i >= 0) {
        scan->intensities[bin] = read<float>(point + offset_i);
      }
    }
  }

  pub_->publish(std::move(scan));
}

}  // namespace velodyne_laserscan

RCLCPP_COMPONENTS_REGISTER_NODE(velodyne_laserscan::VelodyneLaserScan)
