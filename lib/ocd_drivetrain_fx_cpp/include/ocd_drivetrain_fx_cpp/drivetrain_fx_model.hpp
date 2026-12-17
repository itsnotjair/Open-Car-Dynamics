// Copyright 2026 ryen stuff

#pragma once

#include <algorithm>
#include <cassert>
#include <cmath>

#include "ocd_drivetrain_model_base_cpp/base_class.hpp"
#include "ocd_drivetrain_model_base_cpp/concept.hpp"
#include "ocd_drivetrain_rwd_lsd_cpp/drivetrain_rwd_lsd_model.hpp"

namespace tam::ocd::drivetrain
{
/**
 * @brief Longitudinal force (Fx) adapter wrapping DrivetrainModel_RWD_LSD.
 * Translates scalar longitudinal force commands [N] into wheel/transmission torques [Nm].
 */
class DrivetrainFxModel final : public tam::ocd::interfaces::DrivetrainModelBase<
                                  double, void, DrivetrainModel_RWD_LSD::k_state_vector_length,
                                  DrivetrainModel_RWD_LSD::StateNamesTrait>
{
public:
  using BaseType = tam::ocd::interfaces::DrivetrainModelBase<
    double, void, DrivetrainModel_RWD_LSD::k_state_vector_length,
    DrivetrainModel_RWD_LSD::StateNamesTrait>;
  using double_per_wheel_t = tam::types::common::DataPerWheel<double>;

  DrivetrainFxModel()
  {
    auto param_mgr = base_model_.get_param_manager();
    assert(param_mgr != nullptr && "DrivetrainModel_RWD_LSD returned null param_manager");

    if (param_mgr) {
      param_mgr->declare_parameter(
        "drivetrain.brake_bias_front", &params_.brake_bias_front, 0.6,
        tam::pmg::ParameterType::DOUBLE, "Front axle brake force distribution [0.0, 1.0]");
      param_mgr->declare_parameter(
        "drivetrain.wheel_radius_m", &params_.wheel_radius_m, 0.3,
        tam::pmg::ParameterType::DOUBLE, "Effective rolling radius [m]");
      // Preserving exact parameter key spelling to maintain config compatibility
      param_mgr->declare_parameter(
        "drivetrain.intertia_kgm2", &params_.inertia_kgm2, 0.0,
        tam::pmg::ParameterType::DOUBLE, "Reflected engine rotational inertia at wheels [kg*m^2]");
    }
  }

  // --- State & Input Mutators ---

  void set_x_vec(const StateVectorType & x_vec) override
  {
    base_model_.set_x_vec(x_vec);
  }

  void set_driver_input(const double & desired_fx_N) override
  {
    // Guard against NaN/Inf from upstream controllers before they poison the integrator
    const double safe_fx_N = std::isfinite(desired_fx_N) ? desired_fx_N : 0.0;
    const double radius_m = std::max(0.0, params_.wheel_radius_m);
    const double brake_bias = std::clamp(params_.brake_bias_front, 0.0, 1.0);

    DrivetrainModel_RWD_LSD::DriverInputType driver_input{};
    driver_input.current_engine_inertia_at_wheels_kgm2 = std::max(0.0, params_.inertia_kgm2);

    if (safe_fx_N >= 0.0) {
      driver_input.transmission_output_torque_Nm = safe_fx_N * radius_m;
      driver_input.brake_torque_per_wheel_Nm = double_per_wheel_t{0.0};
    } else {
      driver_input.transmission_output_torque_Nm = 0.0;

      // Convert total longitudinal braking force [N] to per-wheel braking torque [Nm]
      const double total_brake_force_N = -safe_fx_N;
      const double half_wheel_radius_m = 0.5 * radius_m;
      const double front_wheel_torque_Nm =
        (brake_bias * total_brake_force_N) * half_wheel_radius_m;
      const double rear_wheel_torque_Nm =
        ((1.0 - brake_bias) * total_brake_force_N) * half_wheel_radius_m;

      driver_input.brake_torque_per_wheel_Nm =
        double_per_wheel_t::from_front_and_rear(front_wheel_torque_Nm, rear_wheel_torque_Nm);
    }

    base_model_.set_driver_input(driver_input);
  }

  void set_load(const double_per_wheel_t & drivetrain_load_torque_per_wheel_Nm) override
  {
    base_model_.set_load(drivetrain_load_torque_per_wheel_Nm);
  }

  // --- Simulation Step ---

  void evaluate() override
  {
    base_model_.evaluate();
  }

  // --- Observers ---

  [[nodiscard]] double_per_wheel_t get_wheel_speeds() const override
  {
    return base_model_.get_wheel_speeds();
  }

  void get_feedback() const override
  {
    // FeedbackType is void for this adapter; base model feedback intentionally unused.
  }

  [[nodiscard]] StateVectorType get_x_vec() const override
  {
    return base_model_.get_x_vec();
  }

  [[nodiscard]] StateVectorType get_x_dot_vec() const override
  {
    return base_model_.get_x_dot_vec();
  }

  [[nodiscard]] tam::tsl::LoggerAccessInterface::SharedPtr get_logger() const override
  {
    return base_model_.get_logger();
  }

  [[nodiscard]] tam::pmg::MgmtInterface::SharedPtr get_param_manager() const override
  {
    return base_model_.get_param_manager();
  }

private:
  struct AdditionalParams
  {
    double brake_bias_front{0.6};
    double wheel_radius_m{0.3};
    double inertia_kgm2{0.0};
  };

  AdditionalParams params_{};
  DrivetrainModel_RWD_LSD base_model_{};
};

static_assert(
  tam::ocd::interfaces::concepts::DrivetrainModel<DrivetrainFxModel>,
  "DrivetrainFxModel does not fulfill the DrivetrainModel concept");

}  // namespace tam::ocd::drivetrain
