#ifndef MRS_DYNAMICS_SIMULATOR_CORE_FIXED_WING_HPP
#define MRS_DYNAMICS_SIMULATOR_CORE_FIXED_WING_HPP

#include <mrs_dynamics_simulator/core/rigid_body_model.hpp>

namespace mrs_dynamics_simulator
{

/**
 * @brief Fixed-wing aircraft with a conventional tail and a single pusher/puller propeller.
 *
 * Aerodynamic coefficient model from R. W. Beard, T. W. McLain, "Small Unmanned Aircraft:
 * Theory and Practice", Princeton University Press, 2012, chapter 4. The book uses the FRD
 * body frame, the coefficients are evaluated in FRD here and the resulting wrench is converted
 * into the FLU body frame used by the rest of the simulator.
 *
 * Control surface sign convention (as in the book):
 *   * aileron  > 0 -> right wing down (positive FRD roll moment)
 *   * elevator > 0 -> trailing edge down -> nose-down moment
 *   * rudder   > 0 -> nose-left moment
 */
class FixedWingModel : public RigidBodyModel {

public:
  struct Params
  {
    RigidBodyParams rigid_body;

    // | ---------------------- geometry ---------------------- |

    double wing_area  = 0.55;    // S [m^2]
    double wing_span  = 2.8956;  // b [m]
    double wing_chord = 0.18994; // c [m]

    // | ------------------------ lift ------------------------ |

    double CL_0       = 0.28;
    double CL_alpha   = 3.45;
    double CL_q       = 0.0;
    double CL_delta_e = -0.36;

    // stall model, blending flat-plate lift above alpha_0
    double stall_M       = 50.0;
    double stall_alpha_0 = 0.4712; // [rad]

    // | ------------------------ drag ------------------------ |

    double CD_p       = 0.0437; // parasitic drag
    double CD_q       = 0.0;
    double CD_delta_e = 0.0;
    double oswald     = 0.9;

    // | ---------------------- pitching ---------------------- |

    double Cm_0       = -0.02338;
    double Cm_alpha   = -0.38;
    double Cm_q       = -3.6;
    double Cm_delta_e = -0.5;

    // | ------------------- lateral force ------------------- |

    double CY_0       = 0.0;
    double CY_beta    = -0.98;
    double CY_p       = 0.0;
    double CY_r       = 0.0;
    double CY_delta_a = 0.0;
    double CY_delta_r = -0.17;

    // | ----------------------- rolling ---------------------- |

    double Cl_0       = 0.0;
    double Cl_beta    = -0.12;
    double Cl_p       = -0.26;
    double Cl_r       = 0.14;
    double Cl_delta_a = 0.08;
    double Cl_delta_r = 0.105;

    // | ----------------------- yawing ----------------------- |

    double Cn_0       = 0.0;
    double Cn_beta    = 0.25;
    double Cn_p       = 0.022;
    double Cn_r       = -0.35;
    double Cn_delta_a = 0.06;
    double Cn_delta_r = -0.032;

    // | --------------------- propulsion --------------------- |

    // T = 0.5 * rho * S_prop * C_prop * ((k_motor * throttle)^2 - Va^2)
    double prop_area           = 0.2027; // S_prop [m^2]
    double prop_C              = 1.0;    // C_prop
    double motor_k             = 80.0;   // k_motor [m/s]
    double motor_time_constant = 0.1;    // [s]

    // | ---------------------- actuators --------------------- |

    double max_aileron         = 0.4363; // [rad]
    double max_elevator        = 0.4363; // [rad]
    double max_rudder          = 0.4363; // [rad]
    double servo_time_constant = 0.03;   // [s]
  };

  struct Input
  {
    double aileron  = 0; // [-1, 1]
    double elevator = 0; // [-1, 1]
    double rudder   = 0; // [-1, 1]
    double throttle = 0; // [0, 1]
  };

  explicit FixedWingModel(const Params &params) : RigidBodyModel(params.rigid_body), params_(params) {
  }

  void setInput(const Input &input) {

    if (hasCrashed()) {
      return;
    }

    input_.aileron  = clamp(input.aileron, -1.0, 1.0);
    input_.elevator = clamp(input.elevator, -1.0, 1.0);
    input_.rudder   = clamp(input.rudder, -1.0, 1.0);
    input_.throttle = clamp(input.throttle, 0.0, 1.0);
  }

  void crash() override {
    RigidBodyModel::crash();
    input_ = Input();
  }

  /**
   * @brief the actuator positions after the actuator dynamics
   */
  Input getActuators() const {
    return actuators_;
  }

  struct AirData
  {
    double airspeed = 0; // [m/s]
    double alpha    = 0; // angle of attack [rad]
    double beta     = 0; // sideslip [rad]
  };

  AirData getAirData(const Environment &env) const {
    return computeAirData(state_, env);
  }

  const Params &getParams() const {
    return params_;
  }

protected:
  void updateActuators(const double dt, [[maybe_unused]] const Environment &env) override {

    actuators_.aileron  = firstOrderLag(actuators_.aileron, input_.aileron, params_.servo_time_constant, dt);
    actuators_.elevator = firstOrderLag(actuators_.elevator, input_.elevator, params_.servo_time_constant, dt);
    actuators_.rudder   = firstOrderLag(actuators_.rudder, input_.rudder, params_.servo_time_constant, dt);
    actuators_.throttle = firstOrderLag(actuators_.throttle, input_.throttle, params_.motor_time_constant, dt);
  }

  Wrench computeWrench(const RigidBodyState &state, const Environment &env) const override {

    const Params &p = params_;

    const AirData air = computeAirData(state, env);

    const double Va    = air.airspeed;
    const double alpha = air.alpha;
    const double beta  = air.beta;
    const double rho   = env.air_density;

    // body rates in FRD
    const double rate_p = state.angular_velocity(0);
    const double rate_q = -state.angular_velocity(1);
    const double rate_r = -state.angular_velocity(2);

    const double delta_a = actuators_.aileron * p.max_aileron;
    const double delta_e = actuators_.elevator * p.max_elevator;
    const double delta_r = actuators_.rudder * p.max_rudder;

    Eigen::Vector3d force_frd  = Eigen::Vector3d::Zero();
    Eigen::Vector3d torque_frd = Eigen::Vector3d::Zero();

    // | ------------------- aerodynamics ------------------- |

    if (Va > 0.1) {

      const double q_bar = 0.5 * rho * Va * Va;
      const double S     = p.wing_area;
      const double b     = p.wing_span;
      const double c     = p.wing_chord;

      // lift with the stall blending
      const double e_neg = std::exp(-p.stall_M * (alpha - p.stall_alpha_0));
      const double e_pos = std::exp(p.stall_M * (alpha + p.stall_alpha_0));
      const double sigma = (1.0 + e_neg + e_pos) / ((1.0 + e_neg) * (1.0 + e_pos));

      const double sign_alpha = alpha >= 0 ? 1.0 : -1.0;
      const double CL_alpha = (1.0 - sigma) * (p.CL_0 + p.CL_alpha * alpha) + sigma * (2.0 * sign_alpha * std::sin(alpha) * std::sin(alpha) * std::cos(alpha));

      const double aspect_ratio = b * b / S;
      const double CD_alpha     = p.CD_p + std::pow(p.CL_0 + p.CL_alpha * alpha, 2) / (M_PI * p.oswald * aspect_ratio);

      const double lift = q_bar * S * (CL_alpha + p.CL_q * c / (2.0 * Va) * rate_q + p.CL_delta_e * delta_e);
      const double drag = q_bar * S * (CD_alpha + p.CD_q * c / (2.0 * Va) * rate_q + p.CD_delta_e * delta_e);

      force_frd(0) = -std::cos(alpha) * drag + std::sin(alpha) * lift;
      force_frd(2) = -std::sin(alpha) * drag - std::cos(alpha) * lift;
      force_frd(1) =
          q_bar * S *
          (p.CY_0 + p.CY_beta * beta + p.CY_p * b / (2.0 * Va) * rate_p + p.CY_r * b / (2.0 * Va) * rate_r + p.CY_delta_a * delta_a + p.CY_delta_r * delta_r);

      torque_frd(0) =
          q_bar * S * b *
          (p.Cl_0 + p.Cl_beta * beta + p.Cl_p * b / (2.0 * Va) * rate_p + p.Cl_r * b / (2.0 * Va) * rate_r + p.Cl_delta_a * delta_a + p.Cl_delta_r * delta_r);
      torque_frd(1) = q_bar * S * c * (p.Cm_0 + p.Cm_alpha * alpha + p.Cm_q * c / (2.0 * Va) * rate_q + p.Cm_delta_e * delta_e);
      torque_frd(2) =
          q_bar * S * b *
          (p.Cn_0 + p.Cn_beta * beta + p.Cn_p * b / (2.0 * Va) * rate_p + p.Cn_r * b / (2.0 * Va) * rate_r + p.Cn_delta_a * delta_a + p.Cn_delta_r * delta_r);
    }

    // | -------------------- propulsion -------------------- |

    const double motor_speed = p.motor_k * actuators_.throttle;
    const double thrust      = 0.5 * rho * p.prop_area * p.prop_C * (motor_speed * motor_speed - Va * Va);

    // when the airspeed exceeds the propeller wash speed, the book's model yields a large negative thrust,
    // limit it to a small windmilling drag (10 % of the model's value)
    force_frd(0) += std::max(thrust, -0.1 * 0.5 * rho * p.prop_area * p.prop_C * Va * Va);

    // | --------------------- FRD -> FLU --------------------- |

    Wrench wrench;

    wrench.force  = Eigen::Vector3d(force_frd(0), -force_frd(1), -force_frd(2));
    wrench.torque = Eigen::Vector3d(torque_frd(0), -torque_frd(1), -torque_frd(2));

    return wrench;
  }

private:
  Params params_;
  Input  input_;
  Input  actuators_;

  static AirData computeAirData(const RigidBodyState &state, const Environment &env) {

    AirData air;

    // air-relative velocity in FLU, converted to FRD
    const Eigen::Vector3d v_flu = state.orientation.transpose() * (state.velocity - env.wind);

    const double u = v_flu(0);
    const double v = -v_flu(1);
    const double w = -v_flu(2);

    air.airspeed = v_flu.norm();

    if (air.airspeed > 0.1) {
      air.alpha = std::atan2(w, u);
      air.beta  = std::asin(clamp(v / air.airspeed, -1.0, 1.0));
    }

    return air;
  }
};

} // namespace mrs_dynamics_simulator

#endif // MRS_DYNAMICS_SIMULATOR_CORE_FIXED_WING_HPP
