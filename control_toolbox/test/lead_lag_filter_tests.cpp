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

#include <gmock/gmock.h>

// Included before the filter headers on purpose: the filters must not rely on
// EIGEN_INITIALIZE_MATRICES_BY_NAN, which has no effect if Eigen was included before.
#include <Eigen/Core>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include "control_toolbox/lead_lag_filter.hpp"
#include "geometry_msgs/msg/wrench_stamped.hpp"

TEST(LeadLagFilterTest, ComputesExactTustinCoefficients)
{
  const double T = 0.02;
  const double gain = 2.5;
  const double w_z = 5.0;
  const double w_p = 20.0;

  control_toolbox::LeadLagFilter<double> filter(T, gain, w_z, w_p);

  const double inv_t2 = 2.0 / T;
  const double expected_k = gain * w_p * (w_z + inv_t2) / (w_z * (w_p + inv_t2));
  const double expected_a = (inv_t2 - w_z) / (inv_t2 + w_z);
  const double expected_b = (inv_t2 - w_p) / (inv_t2 + w_p);

  EXPECT_NEAR(filter.k(), expected_k, 1e-12);
  EXPECT_NEAR(filter.a(), expected_a, 1e-12);
  EXPECT_NEAR(filter.b(), expected_b, 1e-12);
}

TEST(LeadLagFilterTest, RejectsInvalidParameters)
{
  EXPECT_THROW(control_toolbox::LeadLagFilter<double>(0.0, 1.0, 1.0, 2.0), std::invalid_argument);
  EXPECT_THROW(control_toolbox::LeadLagFilter<double>(-0.01, 1.0, 1.0, 2.0), std::invalid_argument);
  EXPECT_THROW(
    control_toolbox::LeadLagFilter<double>(
      0.01, std::numeric_limits<double>::quiet_NaN(), 1.0, 2.0),
    std::invalid_argument);
  EXPECT_THROW(control_toolbox::LeadLagFilter<double>(0.01, 1.0, 0.0, 2.0), std::invalid_argument);
  EXPECT_THROW(control_toolbox::LeadLagFilter<double>(0.01, 1.0, 1.0, -2.0), std::invalid_argument);

  control_toolbox::LeadLagFilter<double> filter(0.01, 1.0, 1.0, 2.0);
  ASSERT_TRUE(filter.configure());
  double out = 0.0;
  EXPECT_THROW(filter.update(1.0, out, 0.0), std::invalid_argument);
  EXPECT_THROW(
    filter.update(1.0, out, std::numeric_limits<double>::infinity()), std::invalid_argument);
}

TEST(LeadLagFilterTest, ThrowsWhenUnconfigured)
{
  control_toolbox::LeadLagFilter<double> filter(0.01, 1.0, 2.0, 10.0);
  double out = 0.0;
  EXPECT_THROW(filter.update(1.0, out), std::runtime_error);
  EXPECT_THROW(filter.update(1.0, out, 0.02), std::runtime_error);
}

TEST(LeadLagFilterTest, EqualPoleZeroActsAsPureGain)
{
  control_toolbox::LeadLagFilter<double> filter(0.01, 3.0, 10.0, 10.0);
  ASSERT_TRUE(filter.configure(0.0));

  double out = 0.0;
  ASSERT_TRUE(filter.update(2.0, out));
  EXPECT_NEAR(out, 6.0, 1e-12);
  ASSERT_TRUE(filter.update(-1.5, out));
  EXPECT_NEAR(out, -4.5, 1e-12);
}

TEST(LeadLagFilterTest, BumplessSteadyStateInitialization)
{
  control_toolbox::LeadLagFilter<double> filter(0.01, 2.0, 5.0, 20.0);
  ASSERT_TRUE(filter.configure());

  double out = 0.0;
  ASSERT_TRUE(filter.update(4.0, out));
  EXPECT_NEAR(out, 8.0, 1e-12);

  // Constant input continues producing steady-state gain * input
  for (int i = 0; i < 10; ++i)
  {
    ASSERT_TRUE(filter.update(4.0, out));
    EXPECT_NEAR(out, 8.0, 1e-12);
  }
}

TEST(LeadLagFilterTest, LeadAndLagStepResponseMatchesDifferenceEquation)
{
  // Lead compensator (w_z < w_p) boosts initial step above DC gain then settles to gain
  {
    const double T = 0.05;
    const double gain = 2.0;
    const double w_z = 2.0;
    const double w_p = 10.0;
    control_toolbox::LeadLagFilter<double> lead(T, gain, w_z, w_p);
    ASSERT_TRUE(lead.configure(0.0));

    double out = 0.0;
    ASSERT_TRUE(lead.update(1.0, out));
    const double k = lead.k();
    const double a = lead.a();
    const double b = lead.b();
    EXPECT_GT(out, gain);
    EXPECT_NEAR(out, k, 1e-12);

    double y_prev = out;
    double x_prev = 1.0;
    for (int i = 0; i < 50; ++i)
    {
      ASSERT_TRUE(lead.update(1.0, out));
      const double expected = b * y_prev + k * (1.0 - a * x_prev);
      EXPECT_NEAR(out, expected, 1e-12);
      y_prev = expected;
      x_prev = 1.0;
    }
    EXPECT_NEAR(out, gain, 1e-4);
  }

  // Lag compensator (w_p < w_z) attenuates initial step below DC gain then rises toward gain
  {
    const double T = 0.05;
    const double gain = 2.0;
    const double w_z = 10.0;
    const double w_p = 2.0;
    control_toolbox::LeadLagFilter<double> lag(T, gain, w_z, w_p);
    ASSERT_TRUE(lag.configure(0.0));

    double out = 0.0;
    ASSERT_TRUE(lag.update(1.0, out));
    EXPECT_LT(out, gain);
    EXPECT_NEAR(out, lag.k(), 1e-12);

    for (int i = 0; i < 200; ++i)
    {
      ASSERT_TRUE(lag.update(1.0, out));
    }
    EXPECT_NEAR(out, gain, 1e-4);
  }
}

TEST(LeadLagFilterTest, RecomputesCoefficientsWhenSampleTimeChanges)
{
  control_toolbox::LeadLagFilter<double> filter(0.01, 1.5, 4.0, 20.0);
  ASSERT_TRUE(filter.configure(0.0));

  double out = 0.0;
  ASSERT_TRUE(filter.update(1.0, out, 0.01));
  const double k1 = filter.k();
  EXPECT_NEAR(out, k1, 1e-12);

  // Switch sample time dt -> 0.05s
  const double new_dt = 0.05;
  const double y1 = out;
  ASSERT_TRUE(filter.update(2.0, out, new_dt));
  EXPECT_NEAR(filter.sampling_interval(), new_dt, 1e-12);
  const double expected = filter.b() * y1 + filter.k() * (2.0 - filter.a() * 1.0);
  EXPECT_NEAR(out, expected, 1e-12);
}

TEST(LeadLagFilterTest, ExplicitInitialInputAndOutputAndNonFiniteSafety)
{
  control_toolbox::LeadLagFilter<double> filter(0.02, 1.0, 5.0, 15.0);
  EXPECT_FALSE(filter.configure(std::numeric_limits<double>::quiet_NaN()));
  EXPECT_FALSE(filter.configure(0.0, std::numeric_limits<double>::infinity()));
  EXPECT_FALSE(filter.is_configured());

  ASSERT_TRUE(filter.configure(1.0, 2.0));
  double out = 0.0;
  EXPECT_FALSE(filter.update(std::numeric_limits<double>::quiet_NaN(), out));
  ASSERT_TRUE(filter.update(3.0, out));
  const double expected = filter.b() * 2.0 + filter.k() * (3.0 - filter.a() * 1.0);
  EXPECT_NEAR(out, expected, 1e-12);
}

TEST(LeadLagFilterTest, SupportsVectorAndWrenchTypes)
{
  control_toolbox::LeadLagFilter<std::vector<double>> vec_filter(0.02, 2.0, 5.0, 15.0);
  const std::vector<double> vec_init = {0.0, 0.0};
  ASSERT_TRUE(vec_filter.configure(vec_init));

  std::vector<double> vec_out(2, 0.0);
  ASSERT_TRUE(vec_filter.update({1.0, -2.0}, vec_out));
  EXPECT_NEAR(vec_out[0], vec_filter.k() * 1.0, 1e-12);
  EXPECT_NEAR(vec_out[1], vec_filter.k() * (-2.0), 1e-12);

  control_toolbox::LeadLagFilter<geometry_msgs::msg::WrenchStamped> wrench_filter(
    0.02, 1.5, 4.0, 12.0);
  geometry_msgs::msg::WrenchStamped init_wrench;
  ASSERT_TRUE(wrench_filter.configure(init_wrench));

  geometry_msgs::msg::WrenchStamped in_wrench, out_wrench;
  in_wrench.header.frame_id = "tool0";
  in_wrench.wrench.force.x = 2.0;
  in_wrench.wrench.torque.z = -4.0;
  ASSERT_TRUE(wrench_filter.update(in_wrench, out_wrench));
  EXPECT_EQ(out_wrench.header.frame_id, "tool0");
  EXPECT_NEAR(out_wrench.wrench.force.x, wrench_filter.k() * 2.0, 1e-12);
  EXPECT_NEAR(out_wrench.wrench.torque.z, wrench_filter.k() * (-4.0), 1e-12);
}

TEST(LeadLagFilterTest, VectorReconfigureResetsStateAndRejectsMismatchedInitialSizes)
{
  control_toolbox::LeadLagFilter<std::vector<double>> filter(0.02, 2.0, 5.0, 20.0);
  EXPECT_FALSE(filter.configure({0.0}, {0.0, 0.0}));
  EXPECT_FALSE(filter.is_configured());

  ASSERT_TRUE(filter.configure());
  std::vector<double> out(2, 0.0);
  ASSERT_TRUE(filter.update({1.0, 2.0}, out));
  ASSERT_TRUE(filter.update({4.0, -1.0}, out));

  // Reconfiguring must clear prior vector state so the next update initializes cleanly at
  // gain * input instead of using history from the previous run.
  ASSERT_TRUE(filter.configure());
  std::vector<double> out_reconf(3, 0.0);
  ASSERT_TRUE(filter.update({3.0, -1.5, 0.5}, out_reconf));
  EXPECT_NEAR(out_reconf[0], 6.0, 1e-12);
  EXPECT_NEAR(out_reconf[1], -3.0, 1e-12);
  EXPECT_NEAR(out_reconf[2], 1.0, 1e-12);
}
