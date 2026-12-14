// Copyright 2026 Drag0nM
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

#include <cmath>
#include <limits>

#include "control_toolbox/sine_sweep.hpp"

#include "gmock/gmock.h"

TEST(SineSweepTest, InitRejectsParametersWithNonFiniteCoefficients)
{
  control_toolbox::SineSweep sweep;

  // A logarithmic sweep cannot start at zero or a negative frequency.
  EXPECT_FALSE(sweep.init(0.0, 1.0, 1.0, 1.0));
  EXPECT_FALSE(sweep.init(-1.0, 1.0, 1.0, 1.0));

  // With equal start and end frequencies log(f_end / f_start) is zero.
  EXPECT_FALSE(sweep.init(1.0, 1.0, 1.0, 1.0));

  // A zero duration makes the sweep coefficients undefined.
  EXPECT_FALSE(sweep.init(1.0, 10.0, 0.0, 1.0));

  // Non-finite parameters cannot produce a finite command either.
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(sweep.init(nan, 1.0, 1.0, 1.0));
  EXPECT_FALSE(sweep.init(1.0, nan, 1.0, 1.0));
  EXPECT_FALSE(sweep.init(1.0, 10.0, nan, 1.0));
  EXPECT_FALSE(sweep.init(1.0, 10.0, 1.0, nan));

  // The checks that already existed keep working.
  EXPECT_FALSE(sweep.init(10.0, 1.0, 1.0, 1.0));
  EXPECT_FALSE(sweep.init(1.0, 10.0, -1.0, 1.0));
  EXPECT_FALSE(sweep.init(1.0, 10.0, 1.0, -1.0));

  // Finite frequencies whose angular frequencies overflow the double range.
  EXPECT_FALSE(sweep.init(1e308, 1.1e308, 1.0, 1.0));

  // K overflows for a huge duration combined with a small frequency ratio.
  EXPECT_FALSE(sweep.init(1.0, 2.0, 1e308, 1.0));

  // A rejected call must leave a successfully initialized sweep usable.
  ASSERT_TRUE(sweep.init(1.0, 10.0, 1.0, 1.0));
  EXPECT_FALSE(sweep.init(1e308, 1.1e308, 1.0, 1.0));
  EXPECT_TRUE(std::isfinite(sweep.update(rclcpp::Duration::from_seconds(0.1))));
}

TEST(SineSweepTest, ValidSweepProducesFiniteCommands)
{
  control_toolbox::SineSweep sweep;
  ASSERT_TRUE(sweep.init(1.0, 10.0, 1.0, 1.0));

  for (int i = 0; i <= 10; ++i)
  {
    const double command = sweep.update(rclcpp::Duration::from_seconds(0.1 * i));
    EXPECT_TRUE(std::isfinite(command));
  }
}
