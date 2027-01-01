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

#ifndef CONTROL_FILTERS__LEAD_LAG_FILTER_HPP_
#define CONTROL_FILTERS__LEAD_LAG_FILTER_HPP_

#include <memory>
#include <stdexcept>
#include <typeinfo>

#include "filters/filter_base.hpp"
#include "geometry_msgs/msg/wrench_stamped.hpp"

#include "control_toolbox/lead_lag_filter.hpp"
#include "control_toolbox/lead_lag_filter_parameters.hpp"

namespace control_filters
{

/***************************************************/
/*! \class LeadLagFilter
  \brief A Lead-Lag compensator filter plugin.

  Wraps control_toolbox::LeadLagFilter<T> as a ros/filters plugin configured via
  sampling_interval, gain, w_z, and w_p ROS parameters.
*/
/***************************************************/

template <typename T>
class LeadLagFilter : public filters::FilterBase<T>
{
public:
  bool configure() override;

  bool update(const T & data_in, T & data_out) override;

private:
  std::shared_ptr<rclcpp::Logger> logger_;
  std::shared_ptr<lead_lag_filter::ParamListener> parameter_handler_;
  lead_lag_filter::Params parameters_;
  std::shared_ptr<control_toolbox::LeadLagFilter<T>> filter_;
};

template <typename T>
bool LeadLagFilter<T>::configure()
{
  logger_.reset(
    new rclcpp::Logger(this->logging_interface_->get_logger().get_child(this->filter_name_)));

  if (!parameter_handler_)
  {
    try
    {
      parameter_handler_ = std::make_shared<lead_lag_filter::ParamListener>(
        this->params_interface_, this->param_prefix_);
    }
    catch (const std::exception & ex)
    {
      RCLCPP_ERROR(
        (*logger_), "LeadLag filter cannot be configured: %s (type : %s)", ex.what(),
        typeid(ex).name());
      parameter_handler_.reset();
      return false;
    }
    catch (...)
    {
      RCLCPP_ERROR((*logger_), "Caught unknown exception while configuring LeadLag filter");
      parameter_handler_.reset();
      return false;
    }
  }
  parameters_ = parameter_handler_->get_params();
  filter_ = std::make_shared<control_toolbox::LeadLagFilter<T>>(
    parameters_.sampling_interval, parameters_.gain, parameters_.w_z, parameters_.w_p);

  return filter_->configure();
}

template <typename T>
bool LeadLagFilter<T>::update(const T & data_in, T & data_out)
{
  if (!this->configured_ || !filter_ || !filter_->is_configured())
  {
    throw std::runtime_error("Filter is not configured");
  }

  if (parameter_handler_->is_old(parameters_))
  {
    parameters_ = parameter_handler_->get_params();
    filter_->set_params(
      parameters_.sampling_interval, parameters_.gain, parameters_.w_z, parameters_.w_p);
  }

  return filter_->update(data_in, data_out);
}

}  // namespace control_filters

#endif  // CONTROL_FILTERS__LEAD_LAG_FILTER_HPP_
