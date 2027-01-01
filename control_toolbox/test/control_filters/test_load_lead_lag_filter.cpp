// Copyright (c) 2026, ros2_control development team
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

#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "gmock/gmock.h"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/utilities.hpp"

#include "control_filters/lead_lag_filter.hpp"

TEST(TestLoadLeadLagFilter, load_lead_lag_filter_double)
{
  pluginlib::ClassLoader<filters::FilterBase<double>> filter_loader(
    "filters", "filters::FilterBase<double>");

  ASSERT_TRUE(filter_loader.isClassAvailable("control_filters/LeadLagFilterDouble"));

  std::shared_ptr<filters::FilterBase<double>> filter;
  ASSERT_NO_THROW(
    filter = filter_loader.createSharedInstance("control_filters/LeadLagFilterDouble"));
  ASSERT_NE(filter, nullptr);
}

TEST(TestLoadLeadLagFilter, load_lead_lag_filter_vector_double)
{
  pluginlib::ClassLoader<filters::FilterBase<std::vector<double>>> filter_loader(
    "filters", "filters::FilterBase<std::vector<double>>");

  ASSERT_TRUE(filter_loader.isClassAvailable("control_filters/LeadLagFilterVectorDouble"));

  std::shared_ptr<filters::FilterBase<std::vector<double>>> filter;
  ASSERT_NO_THROW(
    filter = filter_loader.createSharedInstance("control_filters/LeadLagFilterVectorDouble"));
  ASSERT_NE(filter, nullptr);
}

TEST(TestLoadLeadLagFilter, load_lead_lag_filter_wrench)
{
  pluginlib::ClassLoader<filters::FilterBase<geometry_msgs::msg::WrenchStamped>> filter_loader(
    "filters", "filters::FilterBase<geometry_msgs::msg::WrenchStamped>");

  ASSERT_TRUE(filter_loader.isClassAvailable("control_filters/LeadLagFilterWrench"));

  std::shared_ptr<filters::FilterBase<geometry_msgs::msg::WrenchStamped>> filter;
  ASSERT_NO_THROW(
    filter = filter_loader.createSharedInstance("control_filters/LeadLagFilterWrench"));
  ASSERT_NE(filter, nullptr);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleMock(&argc, argv);
  rclcpp::init(argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
