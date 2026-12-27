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

#include "test_filter_util.hpp"

#include <cmath>
#include <limits>
#include <memory>
#include <vector>

#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "gmock/gmock.h"

#include "control_filters/lead_lag_filter.hpp"

TEST_F(FilterTest, TestLeadLagFilterAllParameters)
{
  std::shared_ptr<filters::FilterBase<double>> filter =
    std::make_shared<control_filters::LeadLagFilter<double>>();

  ASSERT_TRUE(filter->configure(
    "", "TestLeadLagFilter", node_->get_node_logging_interface(),
    node_->get_node_parameters_interface()));

  node_->set_parameter(rclcpp::Parameter("sampling_interval", 0.05));
  node_->set_parameter(rclcpp::Parameter("gain", 1.5));
  ASSERT_TRUE(filter->configure(
    "", "TestLeadLagFilter", node_->get_node_logging_interface(),
    node_->get_node_parameters_interface()));
}

TEST_F(FilterTest, TestLeadLagFilterMissingParameter)
{
  std::shared_ptr<filters::FilterBase<double>> filter =
    std::make_shared<control_filters::LeadLagFilter<double>>();

  ASSERT_FALSE(filter->configure(
    "", "TestLeadLagFilter", node_->get_node_logging_interface(),
    node_->get_node_parameters_interface()));
}

TEST_F(FilterTest, TestLeadLagFilterInvalidThenFixedParameter)
{
  std::shared_ptr<filters::FilterBase<double>> filter =
    std::make_shared<control_filters::LeadLagFilter<double>>();

  // Rejects invalid sampling_interval: 0.0 from YAML and rejects non-finite gain once configured
  ASSERT_FALSE(filter->configure(
    "", "TestLeadLagFilter", node_->get_node_logging_interface(),
    node_->get_node_parameters_interface()));

  // Update the existing parameter if the rclcpp version left it declared; newer rclcpp versions
  // leave invalidly initialized parameters undeclared.
  if (node_->has_parameter("sampling_interval"))
  {
    node_->set_parameter(rclcpp::Parameter("sampling_interval", 0.02));
    ASSERT_TRUE(filter->configure(
      "", "TestLeadLagFilter", node_->get_node_logging_interface(),
      node_->get_node_parameters_interface()));
  }
  else
  {
    ASSERT_THROW(
      node_->set_parameter(rclcpp::Parameter("sampling_interval", 0.02)),
      rclcpp::exceptions::ParameterNotDeclaredException);
  }
}

TEST_F(FilterTest, TestLeadLagFilterThrowsUnconfigured)
{
  std::shared_ptr<filters::FilterBase<double>> filter =
    std::make_shared<control_filters::LeadLagFilter<double>>();
  double in = 1.0;
  double out = 0.0;
  ASSERT_THROW(filter->update(in, out), std::runtime_error);
}

TEST_F(FilterTest, TestLeadLagFilterComputation)
{
  const double T = 0.02;
  const double gain = 2.0;
  const double w_z = 5.0;
  const double w_p = 20.0;

  const double inv_t2 = 2.0 / T;
  const double k = gain * w_p * (w_z + inv_t2) / (w_z * (w_p + inv_t2));
  const double a = (inv_t2 - w_z) / (inv_t2 + w_z);
  const double b = (inv_t2 - w_p) / (inv_t2 + w_p);

  std::shared_ptr<filters::FilterBase<double>> filter =
    std::make_shared<control_filters::LeadLagFilter<double>>();

  ASSERT_TRUE(filter->configure(
    "", "TestLeadLagFilter", node_->get_node_logging_interface(),
    node_->get_node_parameters_interface()));

  // First call initializes bumplessly at steady-state gain * input
  double out = 0.0;
  ASSERT_TRUE(filter->update(1.0, out));
  EXPECT_NEAR(out, gain * 1.0, 1e-12);

  // Step input to 2.0
  double x_prev = 1.0;
  double y_prev = out;
  ASSERT_TRUE(filter->update(2.0, out));
  double expected = b * y_prev + k * (2.0 - a * x_prev);
  EXPECT_NEAR(out, expected, 1e-12);

  // Dynamic parameter update on sampling_interval & gain
  const double new_T = 0.05;
  const double new_gain = 1.0;
  node_->set_parameter(rclcpp::Parameter("sampling_interval", new_T));
  node_->set_parameter(rclcpp::Parameter("gain", new_gain));

  const double new_inv_t2 = 2.0 / new_T;
  const double new_k = new_gain * w_p * (w_z + new_inv_t2) / (w_z * (w_p + new_inv_t2));
  const double new_a = (new_inv_t2 - w_z) / (new_inv_t2 + w_z);
  const double new_b = (new_inv_t2 - w_p) / (new_inv_t2 + w_p);

  x_prev = 2.0;
  y_prev = out;
  ASSERT_TRUE(filter->update(3.0, out));
  const double new_expected = new_b * y_prev + new_k * (3.0 - new_a * x_prev);
  EXPECT_NEAR(out, new_expected, 1e-12);
}

TEST_F(FilterTest, TestLeadLagWrenchFilterComputation)
{
  const double T = 0.02;
  const double gain = 1.5;
  const double w_z = 4.0;
  const double w_p = 16.0;

  const double inv_t2 = 2.0 / T;
  const double k = gain * w_p * (w_z + inv_t2) / (w_z * (w_p + inv_t2));
  const double a = (inv_t2 - w_z) / (inv_t2 + w_z);
  const double b = (inv_t2 - w_p) / (inv_t2 + w_p);

  std::shared_ptr<filters::FilterBase<geometry_msgs::msg::WrenchStamped>> filter =
    std::make_shared<control_filters::LeadLagFilter<geometry_msgs::msg::WrenchStamped>>();

  ASSERT_TRUE(filter->configure(
    "", "TestLeadLagFilter", node_->get_node_logging_interface(),
    node_->get_node_parameters_interface()));

  geometry_msgs::msg::WrenchStamped in;
  in.header.frame_id = "sensor_link";
  in.header.stamp.sec = 42;
  in.wrench.force.x = 1.0;
  in.wrench.force.y = -2.0;
  in.wrench.force.z = 0.5;
  in.wrench.torque.x = 0.1;
  in.wrench.torque.y = -0.2;
  in.wrench.torque.z = 0.3;

  geometry_msgs::msg::WrenchStamped out;
  ASSERT_TRUE(filter->update(in, out));
  EXPECT_EQ(out.header.frame_id, "sensor_link");
  EXPECT_EQ(out.header.stamp.sec, 42);
  EXPECT_NEAR(out.wrench.force.x, gain * 1.0, 1e-12);
  EXPECT_NEAR(out.wrench.force.y, gain * -2.0, 1e-12);
  EXPECT_NEAR(out.wrench.force.z, gain * 0.5, 1e-12);
  EXPECT_NEAR(out.wrench.torque.x, gain * 0.1, 1e-12);
  EXPECT_NEAR(out.wrench.torque.y, gain * -0.2, 1e-12);
  EXPECT_NEAR(out.wrench.torque.z, gain * 0.3, 1e-12);

  geometry_msgs::msg::WrenchStamped in_prev = in;
  geometry_msgs::msg::WrenchStamped out_prev = out;
  in.wrench.force.x = 3.0;
  in.wrench.torque.z = -1.0;
  ASSERT_TRUE(filter->update(in, out));

  EXPECT_NEAR(
    out.wrench.force.x, b * out_prev.wrench.force.x + k * (3.0 - a * in_prev.wrench.force.x),
    1e-12);
  EXPECT_NEAR(
    out.wrench.torque.z, b * out_prev.wrench.torque.z + k * (-1.0 - a * in_prev.wrench.torque.z),
    1e-12);
}

TEST_F(FilterTest, TestLeadLagVectorDoubleFilterComputation)
{
  const double T = 0.02;
  const double gain = 2.0;
  const double w_z = 5.0;
  const double w_p = 20.0;

  const double inv_t2 = 2.0 / T;
  const double k = gain * w_p * (w_z + inv_t2) / (w_z * (w_p + inv_t2));
  const double a = (inv_t2 - w_z) / (inv_t2 + w_z);
  const double b = (inv_t2 - w_p) / (inv_t2 + w_p);

  std::shared_ptr<filters::FilterBase<std::vector<double>>> filter =
    std::make_shared<control_filters::LeadLagFilter<std::vector<double>>>();

  ASSERT_TRUE(filter->configure(
    "", "TestLeadLagFilter", node_->get_node_logging_interface(),
    node_->get_node_parameters_interface()));

  std::vector<double> in1 = {1.0, -2.0, 0.5};
  std::vector<double> out(3, 0.0);
  ASSERT_TRUE(filter->update(in1, out));
  for (size_t i = 0; i < in1.size(); ++i)
  {
    EXPECT_NEAR(out[i], gain * in1[i], 1e-12);
  }

  std::vector<double> in2 = {2.5, 1.0, -1.5};
  std::vector<double> out_prev = out;
  ASSERT_TRUE(filter->update(in2, out));
  for (size_t i = 0; i < in2.size(); ++i)
  {
    const double expected = b * out_prev[i] + k * (in2[i] - a * in1[i]);
    EXPECT_NEAR(out[i], expected, 1e-12);
  }
}

TEST_F(FilterTest, TestLeadLagFilterRejectsNonFiniteDynamicGain)
{
  std::shared_ptr<filters::FilterBase<double>> filter =
    std::make_shared<control_filters::LeadLagFilter<double>>();

  ASSERT_TRUE(filter->configure(
    "", "TestLeadLagFilter", node_->get_node_logging_interface(),
    node_->get_node_parameters_interface()));

  EXPECT_FALSE(
    node_->set_parameter(rclcpp::Parameter("gain", std::numeric_limits<double>::quiet_NaN()))
      .successful);
  EXPECT_FALSE(
    node_->set_parameter(rclcpp::Parameter("gain", std::numeric_limits<double>::infinity()))
      .successful);

  double out = 0.0;
  ASSERT_TRUE(filter->update(1.5, out));
  EXPECT_NEAR(out, 3.0, 1e-12);
}

TEST_F(FilterTest, TestLeadLagFilterInvalidGainParameter)
{
  std::shared_ptr<filters::FilterBase<double>> filter =
    std::make_shared<control_filters::LeadLagFilter<double>>();

  ASSERT_FALSE(filter->configure(
    "", "TestLeadLagFilter", node_->get_node_logging_interface(),
    node_->get_node_parameters_interface()));
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleMock(&argc, argv);
  rclcpp::init(argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
