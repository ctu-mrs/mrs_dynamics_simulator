#ifndef MRS_DYNAMICS_SIMULATOR_CORE_ROCKET_HPP
#define MRS_DYNAMICS_SIMULATOR_CORE_ROCKET_HPP

#include <mrs_dynamics_simulator/core/rigid_body_model.hpp>

namespace mrs_dynamics_simulator
{

/**
 * @brief Single-engine rocket with a gimballed, throttleable engine and roll-control thrusters.
 *
 * * the rocket's long axis is the body z axis, the engine pushes along +z,
 * * the mass decreases as the propellant burns (m_dot = thrust / (Isp * g0)), the inertia
 *   scales proportionally to the mass,
 * * aerodynamics: axial drag and a cross-flow normal force acting in the center of pressure
 *   (below the center of mass for a passively stable rocket).
 */
class RocketModel : public RigidBodyModel {

public:
  struct Params
  {
    RigidBodyParams rigid_body; // the mass and inertia are overridden by the values below

    double          dry_mass        = 20.0;                                           // [kg]
    double          propellant_mass = 10.0;                                           // [kg], initial
    Eigen::Matrix3d inertia_full    = Eigen::Vector3d(10.0, 10.0, 0.15).asDiagonal(); // [kg m^2], with the full propellant tanks

    // | ---------------------- engine ---------------------- |

    double          max_thrust           = 600.0;                       // [N]
    double          min_throttle         = 0.0;                         // [-], the engine cannot run below this (0 = deep throttling)
    double          isp                  = 200.0;                       // [s]
    Eigen::Vector3d engine_position      = Eigen::Vector3d(0, 0, -1.0); // [m], body frame, the gimbal point
    double          max_gimbal           = 0.15;                        // [rad]
    double          thrust_time_constant = 0.1;                         // [s]
    double          gimbal_time_constant = 0.05;                        // [s]
    double          max_roll_torque      = 5.0;                         // [Nm], roll-control system

    // | ------------------- aerodynamics ------------------- |

    double reference_area     = 0.0314; // [m^2], cross-section
    double side_area          = 0.4;    // [m^2], side projection
    double drag_coeff_axial   = 0.5;
    double drag_coeff_normal  = 1.2;
    double center_of_pressure = -0.3; // [m], body z of the center of pressure
  };

  struct Input
  {
    double throttle = 0; // [0, 1]
    double gimbal_x = 0; // [-1, 1], rotation of the thrust vector about body x
    double gimbal_y = 0; // [-1, 1], rotation of the thrust vector about body y
    double roll     = 0; // [-1, 1], roll-control torque about body z
  };

  explicit RocketModel(const Params &params) : RigidBodyModel(params.rigid_body), params_(params) {

    propellant_mass_ = params_.propellant_mass;

    updateMass();
  }

  void setInput(const Input &input) {

    if (hasCrashed()) {
      return;
    }

    input_.throttle = clamp(input.throttle, 0.0, 1.0);
    input_.gimbal_x = clamp(input.gimbal_x, -1.0, 1.0);
    input_.gimbal_y = clamp(input.gimbal_y, -1.0, 1.0);
    input_.roll     = clamp(input.roll, -1.0, 1.0);

    if (input_.throttle > 0 && input_.throttle < params_.min_throttle) {
      input_.throttle = 0.0; // below the minimum throttle, the engine shuts down
    }
  }

  void crash() override {
    RigidBodyModel::crash();
    input_ = Input();
  }

  double getPropellantMass() const {
    return propellant_mass_;
  }

  /**
   * @brief the current thrust [N]
   */
  double getThrust() const {
    return propellant_mass_ > 0 ? thrust_ : 0.0;
  }

  const Params &getParams() const {
    return params_;
  }

protected:
  void updateActuators(const double dt, const Environment &env) override {

    const double desired_thrust = propellant_mass_ > 0 ? input_.throttle * params_.max_thrust : 0.0;

    thrust_   = firstOrderLag(thrust_, desired_thrust, params_.thrust_time_constant, dt);
    gimbal_x_ = firstOrderLag(gimbal_x_, input_.gimbal_x * params_.max_gimbal, params_.gimbal_time_constant, dt);
    gimbal_y_ = firstOrderLag(gimbal_y_, input_.gimbal_y * params_.max_gimbal, params_.gimbal_time_constant, dt);

    // the propellant consumed during this step, approximated with the thrust at its beginning
    if (propellant_mass_ > 0 && params_.isp > 0) {

      const double g0 = 9.80665;

      propellant_mass_ = std::max(0.0, propellant_mass_ - thrust_ / (params_.isp * g0) * dt);

      updateMass();
    }

    (void)env;
  }

  Wrench computeWrench(const RigidBodyState &state, const Environment &env) const override {

    Wrench wrench;

    // | ---------------------- engine ---------------------- |

    const double thrust = getThrust();

    if (thrust > 0) {

      const Eigen::Vector3d direction =
          (Eigen::AngleAxisd(gimbal_y_, Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(gimbal_x_, Eigen::Vector3d::UnitX())) * Eigen::Vector3d::UnitZ();

      const Eigen::Vector3d force = thrust * direction;

      wrench.force += force;
      wrench.torque += params_.engine_position.cross(force);
    }

    wrench.torque(2) += input_.roll * params_.max_roll_torque;

    // | ------------------- aerodynamics ------------------- |

    const Eigen::Vector3d v_rel = state.orientation.transpose() * (state.velocity - env.wind);

    const double          v_axial   = v_rel(2);
    const Eigen::Vector3d v_lateral = Eigen::Vector3d(v_rel(0), v_rel(1), 0);

    const double q = 0.5 * env.air_density;

    const Eigen::Vector3d f_axial  = Eigen::Vector3d(0, 0, -q * params_.reference_area * params_.drag_coeff_axial * std::abs(v_axial) * v_axial);
    const Eigen::Vector3d f_normal = -q * params_.side_area * params_.drag_coeff_normal * v_lateral.norm() * v_lateral;

    wrench.force += f_axial + f_normal;
    wrench.torque += Eigen::Vector3d(0, 0, params_.center_of_pressure).cross(f_normal);

    return wrench;
  }

private:
  Params params_;
  Input  input_;

  double propellant_mass_ = 0;
  double thrust_          = 0;
  double gimbal_x_        = 0;
  double gimbal_y_        = 0;

  void updateMass() {

    const double mass      = params_.dry_mass + propellant_mass_;
    const double mass_full = params_.dry_mass + params_.propellant_mass;

    setMassProperties(mass, params_.inertia_full * (mass / mass_full));
  }
};

} // namespace mrs_dynamics_simulator

#endif // MRS_DYNAMICS_SIMULATOR_CORE_ROCKET_HPP
