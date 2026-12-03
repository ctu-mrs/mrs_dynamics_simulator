#ifndef MRS_DYNAMICS_SIMULATOR_CORE_MARINE_VEHICLE_HPP
#define MRS_DYNAMICS_SIMULATOR_CORE_MARINE_VEHICLE_HPP

#include <mrs_dynamics_simulator/core/rigid_body_model.hpp>
#include <mrs_dynamics_simulator/core/thrusters.hpp>

namespace mrs_dynamics_simulator
{

/**
 * @brief 6-DOF marine craft, covers both surface vessels and underwater vehicles.
 *
 * Simplified Fossen-style model:
 *   * added mass and linear + quadratic damping (diagonal, body frame, relative to the water current),
 *   * buoyancy from a prismatic hull approximation: displaced volume = waterplane_area * submerged height,
 *     acting in the center of buoyancy,
 *   * optional metacentric restoring moments (for surface vessels, whose stability comes from the hull shape),
 *   * a set of thrusters producing thrust only under the water.
 *
 * The hydrodynamic terms (added mass, damping) fade in as the hull gets submerged, they apply
 * fully once 10 % of the hull height is under the water.
 */
class MarineVehicleModel : public RigidBodyModel {

public:
  struct Params
  {
    RigidBodyParams rigid_body;

    // | ------------------------ hull ------------------------ |

    double          waterplane_area      = 1.0;                     // [m^2], displaced volume = waterplane_area * submerged height
    double          hull_height          = 0.5;                     // [m]
    double          keel_z               = -0.25;                   // [m], body-frame z of the bottom of the hull
    Eigen::Vector3d center_of_buoyancy   = Eigen::Vector3d::Zero(); // [m], body frame
    double          metacentric_height_t = 0.0;                     // [m], transverse GM, adds roll restoring moment
    double          metacentric_height_l = 0.0;                     // [m], longitudinal GM, adds pitch restoring moment

    // | ---------------------- damping ---------------------- |

    Vector6d damping_linear    = Vector6d::Zero(); // [N s/m, N m s/rad], [u v w p q r]
    Vector6d damping_quadratic = Vector6d::Zero(); // [N s^2/m^2, N m s^2/rad^2]

    // | --------------------- thrusters --------------------- |

    std::vector<ThrusterParams> thrusters;
  };

  explicit MarineVehicleModel(const Params &params) : RigidBodyModel(params.rigid_body), params_(params), thrusters_(params.thrusters) {
  }

  /**
   * @brief normalized thruster commands in [-1, 1]
   */
  void setInput(const Eigen::VectorXd &thruster_cmd) {

    if (hasCrashed()) {
      return;
    }

    thrusters_.setInput(thruster_cmd);
  }

  void crash() override {
    RigidBodyModel::crash();
    thrusters_.stop();
  }

  size_t getThrusterCount() const {
    return thrusters_.size();
  }

  Eigen::VectorXd getThrusts() const {
    return thrusters_.getThrusts();
  }

  /**
   * @brief submerged fraction of the hull height, [0, 1]
   */
  double getSubmergedFraction(const RigidBodyState &state, const Environment &env) const {

    const auto surface = env.waterSurface(state.position(0), state.position(1));

    if (!surface) {
      return 0.0;
    }

    const double keel_world_z = state.position(2) + params_.keel_z;

    return clamp((*surface - keel_world_z) / params_.hull_height, 0.0, 1.0);
  }

  /**
   * @brief depth of the body origin under the water surface [m], negative above the surface
   */
  std::optional<double> getDepth(const Environment &env) const {

    const auto surface = env.waterSurface(state_.position(0), state_.position(1));

    if (!surface) {
      return std::nullopt;
    }

    return *surface - state_.position(2);
  }

  const Params &getParams() const {
    return params_;
  }

protected:
  void updateActuators(const double dt, [[maybe_unused]] const Environment &env) override {
    thrusters_.update(dt);
  }

  double addedMassScale(const RigidBodyState &state, const Environment &env) const override {
    return hydroScale(getSubmergedFraction(state, env));
  }

  Wrench computeWrench(const RigidBodyState &state, const Environment &env) const override {

    Wrench wrench;

    const double submerged = getSubmergedFraction(state, env);

    if (submerged <= 0) {
      return wrench;
    }

    const Eigen::Matrix3d &R = state.orientation;

    // | --------------------- buoyancy --------------------- |

    const double          volume     = params_.waterplane_area * params_.hull_height * submerged;
    const double          buoyancy   = env.water_density * env.g * volume;
    const Eigen::Vector3d f_buoyancy = R.transpose() * Eigen::Vector3d(0, 0, buoyancy);

    wrench.force += f_buoyancy;
    wrench.torque += params_.center_of_buoyancy.cross(f_buoyancy);

    // metacentric restoring moments, the roll and pitch angles in the FLU convention
    const double roll  = std::atan2(R(2, 1), R(2, 2));
    const double pitch = -std::asin(clamp(R(2, 0), -1.0, 1.0));

    wrench.torque(0) -= buoyancy * params_.metacentric_height_t * std::sin(roll) * std::cos(pitch);
    wrench.torque(1) -= buoyancy * params_.metacentric_height_l * std::sin(pitch);

    // | ---------------------- damping --------------------- |

    const double hydro_scale = hydroScale(submerged);

    Vector6d nu_r;
    nu_r << R.transpose() * (state.velocity - env.current), state.angular_velocity;

    const Vector6d damping = -(params_.damping_linear.array() * nu_r.array() + params_.damping_quadratic.array() * nu_r.array().abs() * nu_r.array()).matrix();

    wrench.force += hydro_scale * damping.head<3>();
    wrench.torque += hydro_scale * damping.tail<3>();

    // | -------------------- propulsion -------------------- |

    wrench += thrusters_.getWrench(state, env);

    return wrench;
  }

private:
  Params      params_;
  ThrusterSet thrusters_;

  static double hydroScale(const double submerged_fraction) {
    return clamp(submerged_fraction / 0.1, 0.0, 1.0);
  }
};

} // namespace mrs_dynamics_simulator

#endif // MRS_DYNAMICS_SIMULATOR_CORE_MARINE_VEHICLE_HPP
