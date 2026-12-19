// Copyright 2026 Intelligent Robotics Lab
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// crom::to_ros / crom::from_ros against the types rosidl generates, in one program.

#include <gtest/gtest.h>

#include <unistd.h>

#include <cmath>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <string>
#include <type_traits>
#include <vector>

#include "crom/crom.hpp"
#include "crom/ros/example_interfaces/msg/w_string.hpp"
#include "crom/ros/geometry_msgs/msg/twist_stamped.hpp"
#include "crom/ros/nav_msgs/msg/path.hpp"
#include "crom/ros/sensor_msgs/msg/camera_info.hpp"
#include "crom/ros/sensor_msgs/msg/laser_scan.hpp"
#include "crom/ros/sensor_msgs/msg/point_cloud2.hpp"

// Each side gives the type of the other.
static_assert(std::is_same_v<
    decltype(crom::to_ros(crom::geometry_msgs::msg::TwistStamped{})), geometry_msgs::msg::TwistStamped>);
static_assert(std::is_same_v<
    decltype(crom::from_ros(geometry_msgs::msg::TwistStamped{})), crom::geometry_msgs::msg::TwistStamped>);

TEST(RosConvert, nested_messages_strings_and_times_go_and_come_back)
{
  crom::geometry_msgs::msg::TwistStamped ours;
  ours.header.frame_id = "base_link";
  ours.header.stamp.sec = -3;  // before the epoch: kept as it is
  ours.header.stamp.nanosec = 999999999;
  ours.twist.linear.x = 0.5;
  ours.twist.angular.z = -std::numeric_limits<double>::max();
  const auto theirs = crom::to_ros(ours);
  EXPECT_EQ(theirs.header.frame_id, "base_link");
  EXPECT_EQ(theirs.header.stamp.sec, -3);
  EXPECT_EQ(theirs.header.stamp.nanosec, 999999999u);
  EXPECT_EQ(theirs.twist.linear.x, 0.5);
  EXPECT_EQ(theirs.twist.angular.z, -std::numeric_limits<double>::max());
  EXPECT_EQ(crom::from_ros(theirs), ours);
}

TEST(RosConvert, a_default_message_stays_a_default_message)
{
  EXPECT_EQ(crom::from_ros(crom::to_ros(crom::nav_msgs::msg::Path{})), crom::nav_msgs::msg::Path{});
  EXPECT_TRUE(crom::to_ros(crom::sensor_msgs::msg::PointCloud2{}).data.empty());
}

TEST(RosConvert, sequences_of_messages_keep_their_order_and_their_content)
{
  nav_msgs::msg::Path theirs;
  theirs.header.frame_id = "map";
  for (int i = 0; i < 1000; ++i) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "map" + std::to_string(i);
    pose.pose.position.x = i;
    pose.pose.orientation.w = 1.0;
    theirs.poses.push_back(pose);
  }
  const auto ours = crom::from_ros(theirs);
  ASSERT_EQ(ours.poses.size(), 1000u);
  EXPECT_EQ(ours.poses[999].header.frame_id, "map999");
  EXPECT_EQ(ours.poses[999].pose.position.x, 999.0);
  EXPECT_EQ(crom::to_ros(ours), theirs);
}

TEST(RosConvert, sequences_of_numbers_and_bytes_with_special_values)
{
  crom::sensor_msgs::msg::LaserScan scan;
  scan.ranges = {0.0f, std::numeric_limits<float>::infinity(), -1.5f, 30.0f};
  scan.intensities = {};
  scan.range_max = 30.0f;
  const auto theirs = crom::to_ros(scan);
  ASSERT_EQ(theirs.ranges.size(), 4u);
  EXPECT_EQ(theirs.ranges[1], std::numeric_limits<float>::infinity());
  EXPECT_TRUE(theirs.intensities.empty());
  EXPECT_EQ(crom::from_ros(theirs), scan);

  // A NaN is carried as NaN (it is never equal to itself, so not compared with ==).
  scan.ranges[0] = std::numeric_limits<float>::quiet_NaN();
  EXPECT_TRUE(std::isnan(crom::to_ros(scan).ranges[0]));

  crom::sensor_msgs::msg::PointCloud2 cloud;
  cloud.height = 1;
  cloud.width = 2;
  cloud.is_bigendian = true;
  cloud.is_dense = false;
  cloud.fields.resize(2);
  cloud.fields[1].name = "intensity";
  cloud.fields[1].datatype = crom::sensor_msgs::msg::PointField::FLOAT32;
  cloud.fields[1].count = 1;
  cloud.data = {0x00, 0x7f, 0x80, 0xff};
  const auto their_cloud = crom::to_ros(cloud);
  EXPECT_EQ(their_cloud.fields[1].name, "intensity");
  EXPECT_EQ(their_cloud.fields[1].datatype, sensor_msgs::msg::PointField::FLOAT32);
  EXPECT_EQ(their_cloud.data, (std::vector<std::uint8_t>{0x00, 0x7f, 0x80, 0xff}));
  EXPECT_TRUE(their_cloud.is_bigendian);
  EXPECT_FALSE(their_cloud.is_dense);
  EXPECT_EQ(crom::from_ros(their_cloud), cloud);
}

TEST(RosConvert, fixed_arrays_are_copied_whole)
{
  sensor_msgs::msg::CameraInfo theirs;
  for (std::size_t i = 0; i < theirs.k.size(); ++i) {
    theirs.k[i] = static_cast<double>(i) + 0.25;
  }
  theirs.p[11] = -7.0;
  theirs.d = {0.1, -0.2, 0.0, 0.0, 0.3};
  theirs.distortion_model = "plumb_bob";
  theirs.roi.do_rectify = true;
  const auto ours = crom::from_ros(theirs);
  EXPECT_EQ(ours.k[8], 8.25);
  EXPECT_EQ(ours.p[11], -7.0);
  EXPECT_EQ(ours.d.size(), 5u);
  EXPECT_EQ(ours.distortion_model, "plumb_bob");
  EXPECT_TRUE(ours.roi.do_rectify);
  EXPECT_EQ(crom::to_ros(ours), theirs);
}

// A-22 (D-128): a port of a message of ROS 2. It carries the message of CROM with that name
// (the same type in the graph, the same bytes), converted at the border: a program with
// rclcpp writes and reads its own types.
TEST(RosConvert, ports_take_and_give_messages_of_ros_2)
{
  const std::string dir = "/dev/shm/crom-rosport-" + std::to_string(getpid());
  std::filesystem::remove_all(dir);
  {
    crom::Component component("ros_types", "/", 6, dir);
    auto ros_out = component.connect_out<geometry_msgs::msg::TwistStamped>("/cmd");
    auto crom_in = component.connect_in<crom::geometry_msgs::msg::TwistStamped>("/cmd");
    auto ros_in = component.connect_in<geometry_msgs::msg::TwistStamped>("/cmd");
    geometry_msgs::msg::TwistStamped cmd;
    cmd.header.frame_id = "base_link";
    cmd.twist.linear.x = 0.25;
    cmd.twist.angular.z = -1.5;
    EXPECT_EQ(ros_out.set(cmd), 1u);
    // Read as CROM's type: the same message.
    const crom::geometry_msgs::msg::TwistStamped * ours = crom_in.get();
    ASSERT_NE(ours, nullptr);
    EXPECT_EQ(*ours, crom::from_ros(cmd));
    // Read as ROS 2's type: what was written.
    const geometry_msgs::msg::TwistStamped * theirs = ros_in.get();
    ASSERT_NE(theirs, nullptr);
    EXPECT_EQ(*theirs, cmd);
    // And the other way: CROM writes, ROS 2's type reads; a big one, on a topic that grows.
    auto crom_out = component.connect_out<crom::sensor_msgs::msg::PointCloud2>(
      "/cloud", crom::Options::with_capacity(64));
    auto cloud_in = component.connect_in<sensor_msgs::msg::PointCloud2>("/cloud");
    crom::sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.frame_id = "lidar";
    cloud.width = 1000;
    cloud.point_step = 16;
    cloud.data.assign(16000, 7);
    crom_out.set(cloud);
    const auto * got = cloud_in.get();
    ASSERT_NE(got, nullptr);
    EXPECT_EQ(got->header.frame_id, "lidar");
    EXPECT_EQ(got->data.size(), 16000u);
    EXPECT_EQ(got->data[15999], 7);
    // A big ROS 2 message written on a topic that grows: converted once, all of it arrives.
    auto ros_cloud_out = component.connect_out<sensor_msgs::msg::PointCloud2>(
      "/cloud2", crom::Options::with_capacity(64));
    auto cloud2_in = component.connect_in<crom::sensor_msgs::msg::PointCloud2>("/cloud2");
    sensor_msgs::msg::PointCloud2 ros_cloud;
    ros_cloud.data.assign(50000, 3);
    ros_cloud_out.set(ros_cloud);
    ASSERT_NE(cloud2_in.get(), nullptr);
    EXPECT_EQ(cloud2_in.get()->data, std::vector<std::uint8_t>(50000, 3));
    // A view of a ROS 2 port reads CROM's view: in place.
    ros_cloud_out.set(ros_cloud);
    auto ros_cloud_in = component.connect_in<sensor_msgs::msg::PointCloud2>("/cloud2");
    const auto view = ros_cloud_in.view();
    ASSERT_TRUE(view.has_value());
    EXPECT_EQ(view->data.size(), 50000u);
  }
  std::filesystem::remove_all(dir);
}

// A wstring is UTF-8 in CROM and UTF-16 in rosidl (std::u16string): converted both ways,
// beyond the basic plane too; what is not UTF-16 is refused, not passed on.
TEST(RosConvert, a_wstring_goes_between_utf8_and_utf16)
{
  crom::example_interfaces::msg::WString ours;
  ours.data = "a\xc3\xb1\xe2\x82\xac\xf0\x9f\x98\x80";  // a ñ € 😀
  const auto theirs = crom::to_ros(ours);
  EXPECT_EQ(theirs.data, std::u16string(u"a\u00f1\u20ac\U0001F600"));
  EXPECT_EQ(crom::from_ros(theirs), ours);
  EXPECT_TRUE(crom::to_ros(crom::example_interfaces::msg::WString{}).data.empty());
  example_interfaces::msg::WString half;
  half.data = std::u16string(1, static_cast<char16_t>(0xd83d));
  EXPECT_THROW(crom::from_ros(half), crom::Error);
}
