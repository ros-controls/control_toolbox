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

#include <string>

#include "control_toolbox/sinusoid.hpp"

#include "gmock/gmock.h"

TEST(SinusoidTest, StringFormatsParametersWithoutWritingToStdStreams)
{
  control_toolbox::Sinusoid sinusoid(1.0, 2.5, 4.0, 0.5);

  testing::internal::CaptureStdout();
  testing::internal::CaptureStderr();
  const std::string formatted = sinusoid.string();
  const std::string out = testing::internal::GetCapturedStdout();
  const std::string err = testing::internal::GetCapturedStderr();

  EXPECT_EQ(formatted, "offset=1 amplitude=2.5 phase=0.5 frequency=4");
  EXPECT_TRUE(out.empty());
  EXPECT_TRUE(err.empty());
}
