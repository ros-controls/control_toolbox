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

#ifndef CONTROL_TOOLBOX__LEAD_LAG_FILTER_HPP_
#define CONTROL_TOOLBOX__LEAD_LAG_FILTER_HPP_

#include <cmath>
#include <stdexcept>

#include "control_toolbox/filter_traits.hpp"

namespace control_toolbox
{

/***************************************************/
/*! \class LeadLagFilter
  \brief A first-order lead-lag compensator filter class.

  Implements the continuous-time transfer function

  \f$ G(s) = \text{gain} \cdot \frac{1 + s / w_z}{1 + s / w_p} \f$

  discretized with the bilinear (Tustin) transform for sample time \f$ T \f$:

  \f$ y[n] = b \, y[n-1] + k \, (x[n] - a \, x[n-1]) \f$

  where:
  \f$ k = \text{gain} \cdot \frac{w_p (w_z + 2/T)}{w_z (w_p + 2/T)} \f$,
  \f$ a = \frac{2/T - w_z}{2/T + w_z} \f$, and
  \f$ b = \frac{2/T - w_p}{2/T + w_p} \f$.

  \section Usage

  Call configure() before calling update() on each control cycle.
*/
/***************************************************/

template <typename T>
class LeadLagFilter
{
public:
  LeadLagFilter();

  LeadLagFilter(double sampling_interval, double gain, double w_z, double w_p);

  ~LeadLagFilter() = default;

  /*!
   * \brief Configure the filter with uninitialized internal state.
   *
   * On the first update() call, internal history is initialized at steady state
   * (\f$ x_{-1} = x_0 \f$, \f$ y_{-1} = \text{gain} \cdot x_0 \f$) so a constant input yields
   * \f$ \text{gain} \cdot x_0 \f$ without an initial transient.
   *
   * \returns true
   */
  bool configure();

  /*!
   * \brief Configure the filter at steady state for \p initial_state.
   *
   * Initializes \f$ x_{-1} = \text{initial\_state} \f$ and
   * \f$ y_{-1} = \text{gain} \cdot \text{initial\_state} \f$.
   *
   * \param initial_state Steady-state input value
   * \returns false if \p initial_state is not finite, true otherwise
   */
  bool configure(const T & initial_state);

  /*!
   * \brief Configure the filter with explicit previous input and output states.
   *
   * \param initial_input Previous input value \f$ x_{-1} \f$
   * \param initial_output Previous output value \f$ y_{-1} \f$
   * \returns false if either state is not finite, true otherwise
   */
  bool configure(const T & initial_input, const T & initial_output);

  /*!
   * \brief Apply one step of the lead-lag compensator using the configured sampling interval.
   *
   * \param data_in Input sample
   * \param data_out Filtered output sample
   * \returns false if \p data_in is not finite, true otherwise
   */
  bool update(const T & data_in, T & data_out);

  /*!
   * \brief Apply one step of the lead-lag compensator with an explicit sample time.
   *
   * Recomputes the discrete Tustin coefficients whenever \p dt differs from the current
   * sampling interval.
   *
   * \param data_in Input sample
   * \param data_out Filtered output sample
   * \param dt Sample time \f$ T \f$ in seconds (must be finite and positive)
   * \returns false if \p data_in is not finite, true otherwise
   */
  bool update(const T & data_in, T & data_out, double dt);

  bool is_configured() const { return configured_; }

  /*!
   * \brief Set continuous parameters and recompute discrete Tustin coefficients.
   *
   * \param sampling_interval Sample period \f$ T \f$ in seconds (> 0)
   * \param gain DC gain
   * \param w_z Zero corner frequency in rad/s (> 0)
   * \param w_p Pole corner frequency in rad/s (> 0)
   */
  void set_params(double sampling_interval, double gain, double w_z, double w_p);

  double sampling_interval() const { return sampling_interval_; }
  double gain() const { return gain_; }
  double w_z() const { return w_z_; }
  double w_p() const { return w_p_; }
  double k() const { return k_; }
  double a() const { return a_; }
  double b() const { return b_; }

private:
  void compute_coefficients();
  bool step(const T & data_in, T & data_out);

  double sampling_interval_;
  double gain_;
  double w_z_;
  double w_p_;

  double k_;
  double a_;
  double b_;

  using Traits = FilterTraits<T>;
  using StorageType = typename Traits::StorageType;

  StorageType old_value_;
  StorageType filtered_old_value_;

  bool configured_ = false;
};

template <typename T>
LeadLagFilter<T>::LeadLagFilter() : sampling_interval_(0.01), gain_(1.0), w_z_(1.0), w_p_(1.0)
{
  compute_coefficients();
}

template <typename T>
LeadLagFilter<T>::LeadLagFilter(double sampling_interval, double gain, double w_z, double w_p)
{
  set_params(sampling_interval, gain, w_z, w_p);
}

template <typename T>
void LeadLagFilter<T>::compute_coefficients()
{
  const double inv_t2 = 2.0 / sampling_interval_;
  k_ = gain_ * w_p_ * (w_z_ + inv_t2) / (w_z_ * (w_p_ + inv_t2));
  a_ = (inv_t2 - w_z_) / (inv_t2 + w_z_);
  b_ = (inv_t2 - w_p_) / (inv_t2 + w_p_);
}

template <typename T>
void LeadLagFilter<T>::set_params(double sampling_interval, double gain, double w_z, double w_p)
{
  if (!std::isfinite(sampling_interval) || sampling_interval <= 0.0)
  {
    throw std::invalid_argument("sampling_interval must be finite and positive");
  }
  if (!std::isfinite(gain))
  {
    throw std::invalid_argument("gain must be finite");
  }
  if (!std::isfinite(w_z) || w_z <= 0.0)
  {
    throw std::invalid_argument("w_z must be finite and positive");
  }
  if (!std::isfinite(w_p) || w_p <= 0.0)
  {
    throw std::invalid_argument("w_p must be finite and positive");
  }

  sampling_interval_ = sampling_interval;
  gain_ = gain;
  w_z_ = w_z;
  w_p_ = w_p;
  compute_coefficients();
}

template <typename T>
bool LeadLagFilter<T>::configure()
{
  // Clear container-backed StorageTypes (where FilterTraits::initialize is a no-op) so a
  // reconfigure starts from an uninitialized state rather than reusing stale history.
  old_value_ = StorageType{};
  filtered_old_value_ = StorageType{};
  Traits::initialize(old_value_);
  Traits::initialize(filtered_old_value_);
  configured_ = true;
  return true;
}

template <typename T>
bool LeadLagFilter<T>::configure(const T & initial_state)
{
  if (!Traits::is_finite(initial_state))
  {
    return false;
  }

  StorageType storage_init;
  Traits::assign(storage_init, initial_state);
  Traits::assign(old_value_, storage_init);
  filtered_old_value_ = gain_ * storage_init;
  configured_ = true;
  return true;
}

template <typename T>
bool LeadLagFilter<T>::configure(const T & initial_input, const T & initial_output)
{
  if (!Traits::is_finite(initial_input) || !Traits::is_finite(initial_output))
  {
    return false;
  }

  StorageType storage_in;
  StorageType storage_out;
  Traits::assign(storage_in, initial_input);
  Traits::assign(storage_out, initial_output);
  try
  {
    T empty_out{};
    Traits::validate_input(initial_input, storage_out, empty_out);
  }
  catch (const std::runtime_error &)
  {
    return false;
  }

  Traits::assign(old_value_, storage_in);
  Traits::assign(filtered_old_value_, storage_out);
  configured_ = true;
  return true;
}

template <typename T>
bool LeadLagFilter<T>::step(const T & data_in, T & data_out)
{
  if (Traits::is_nan(filtered_old_value_) || Traits::is_empty(filtered_old_value_))
  {
    if (!Traits::is_finite(data_in))
    {
      return false;
    }

    StorageType storage_in;
    Traits::assign(storage_in, data_in);
    Traits::assign(old_value_, storage_in);
    filtered_old_value_ = gain_ * storage_in;
    Traits::assign(data_out, filtered_old_value_);
    Traits::add_metadata(data_out, data_in);
    return true;
  }

  Traits::validate_input(data_in, filtered_old_value_, data_out);

  if (!Traits::is_finite(data_in))
  {
    return false;
  }

  StorageType storage_in;
  Traits::assign(storage_in, data_in);

  // Use addition with (-a_) so types like FilterVector (which lack operator-) work uniformly.
  StorageType filtered_value = b_ * filtered_old_value_ + k_ * (storage_in + (-a_) * old_value_);

  Traits::assign(old_value_, storage_in);
  Traits::assign(filtered_old_value_, filtered_value);
  Traits::assign(data_out, filtered_value);
  Traits::add_metadata(data_out, data_in);

  return true;
}

template <typename T>
bool LeadLagFilter<T>::update(const T & data_in, T & data_out)
{
  if (!configured_)
  {
    throw std::runtime_error("Filter is not configured");
  }
  return step(data_in, data_out);
}

template <typename T>
bool LeadLagFilter<T>::update(const T & data_in, T & data_out, double dt)
{
  if (!configured_)
  {
    throw std::runtime_error("Filter is not configured");
  }
  if (!std::isfinite(dt) || dt <= 0.0)
  {
    throw std::invalid_argument("dt must be finite and positive");
  }
  if (dt != sampling_interval_)
  {
    sampling_interval_ = dt;
    compute_coefficients();
  }
  return step(data_in, data_out);
}

}  // namespace control_toolbox

#endif  // CONTROL_TOOLBOX__LEAD_LAG_FILTER_HPP_
