// Copyright (c) 2008, Willow Garage, Inc.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the Willow Garage nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

// Original version: Melonee Wise <mwise@willowgarage.com>

#include <math.h>
#include <cmath>

#include "control_toolbox/sine_sweep.hpp"

namespace control_toolbox
{
SineSweep::SineSweep()
: amplitude_(0.0),
  duration_(rclcpp::Duration(0, 0)),
  start_angular_freq_(0.0),
  end_angular_freq_(0.0),
  K_(0.0),
  L_(0.0),
  cmd_(0.0)
{
}

bool SineSweep::init(double start_freq, double end_freq, double duration, double amplitude)
{
  // The sweep coefficients contain log(end_freq / start_freq) and a division by the
  // duration. Reject the parameters that make those expressions non-finite instead of
  // returning true and silently producing a NaN command from update().
  if (
    !std::isfinite(start_freq) || !std::isfinite(end_freq) || !std::isfinite(duration) ||
    !std::isfinite(amplitude))
  {
    return false;
  }
  if (start_freq <= 0.0 || start_freq >= end_freq)
  {
    return false;
  }
  if (duration <= 0.0 || amplitude < 0.0)
  {
    return false;
  }

  // Calculate the coefficients before writing any member, so a rejected call leaves a
  // previously configured sweep untouched. The angular frequencies and both constants can
  // overflow even when the parameters themselves are finite.
  const double start_angular_freq = 2.0 * M_PI * start_freq;
  const double end_angular_freq = 2.0 * M_PI * end_freq;
  if (!std::isfinite(start_angular_freq) || !std::isfinite(end_angular_freq))
  {
    return false;
  }

  const double log_ratio = std::log(end_angular_freq / start_angular_freq);
  if (!std::isfinite(log_ratio) || log_ratio <= 0.0)
  {
    return false;
  }

  const double k = (start_angular_freq * duration) / log_ratio;
  const double l = duration / log_ratio;
  if (!std::isfinite(k) || !std::isfinite(l) || l <= 0.0)
  {
    return false;
  }

  amplitude_ = amplitude;
  duration_ = rclcpp::Duration::from_seconds(duration);
  start_angular_freq_ = start_angular_freq;
  end_angular_freq_ = end_angular_freq;
  K_ = k;
  L_ = l;

  // zero out the command
  cmd_ = 0.0;

  return true;
}

double SineSweep::update(rclcpp::Duration dt)
{
  if (dt <= duration_)
  {
    cmd_ = amplitude_ * sin(K_ * (exp((dt.seconds()) / (L_)) - 1));
  }
  else
  {
    cmd_ = 0.0;
  }

  return cmd_;
}
}  // namespace control_toolbox
