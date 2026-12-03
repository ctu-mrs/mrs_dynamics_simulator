#ifndef MRS_DYNAMICS_SIMULATOR_CORE_RIGID_BODY_MODEL_HPP
#define MRS_DYNAMICS_SIMULATOR_CORE_RIGID_BODY_MODEL_HPP

#include <Eigen/Dense>

#include <cmath>

#include <mrs_dynamics_simulator/core/dynamics_model.hpp>

namespace mrs_dynamics_simulator
{

typedef Eigen::Matrix<double, 6, 1> Vector6d;
typedef Eigen::Matrix<double, 6, 6> Matrix6d;

/**
 * @brief force and torque, both expressed in the body frame
 */
struct Wrench
{
  Eigen::Vector3d force  = Eigen::Vector3d::Zero(); // [N]
  Eigen::Vector3d torque = Eigen::Vector3d::Zero(); // [Nm]

  Wrench &operator+=(const Wrench &other) {
    force += other.force;
    torque += other.torque;
    return *this;
  }
};

struct RigidBodyParams
{
  double          mass    = 1.0;                         // [kg]
  Eigen::Matrix3d inertia = Eigen::Matrix3d::Identity(); // [kg m^2], body frame, about the center of mass

  /**
   * @brief hydrodynamic added mass, 6x6 in the body frame [u v w p q r], zero for aerial vehicles.
   *        Scaled at every step by addedMassScale(), e.g., by the submerged fraction of the hull.
   */
  Matrix6d added_mass = Matrix6d::Zero();

  double collision_radius = 0.5; // [m]

  // | --------------------- ground contact --------------------- |

  bool   ground_contact         = true;  // simulate the contact with the ground
  bool   water_surface_is_solid = false; // true for aerial vehicles: they "land" on the water surface instead of sinking
  double contact_offset         = 0.0;   // distance from the body origin down to the lowest point of the vehicle [m]
  double ground_friction        = 5.0;   // [1/s], decay rate of the horizontal velocity while in contact
  double ground_angular_damping = 10.0;  // [1/s], decay rate of the angular velocity while in contact
};

/**
 * @brief Generic 6-DOF rigid body, the base for most of the vehicle models.
 *
 * The body origin is the center of mass. The equations of motion are formulated in the body
 * frame in the Kirchhoff form, which covers both a plain rigid body and a body with
 * hydrodynamic added mass (Fossen, Handbook of Marine Craft Hydrodynamics and Motion Control):
 *
 *   M * nu_dot + C(nu) * nu = tau,   nu = [v_body; omega_body],   M = M_RB + M_A
 *
 * Gravity is applied here. Everything else (propulsion, aerodynamics, hydrodynamics,
 * buoyancy) is provided by the derived class through computeWrench().
 */
class RigidBodyModel : public DynamicsModel {

public:
  explicit RigidBodyModel(const RigidBodyParams &params) : rb_params_(params) {
    updateMassMatrix(1.0);
  }

  void step(const double dt, const Environment &env) override {

    if (dt <= 0) {
      return;
    }

    updateActuators(dt, env);

    updateMassMatrix(addedMassScale(state_, env));

    const Eigen::Vector3d velocity_before = state_.velocity;

    // | ------------------------ RK4 ------------------------ |

    const StateVector x0 = toVector(state_);

    const StateVector k1 = derivative(x0, env);
    const StateVector k2 = derivative(x0 + 0.5 * dt * k1, env);
    const StateVector k3 = derivative(x0 + 0.5 * dt * k2, env);
    const StateVector k4 = derivative(x0 + dt * k3, env);

    StateVector x1 = x0 + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);

    if (!x1.allFinite()) {
      x1 = x0;
    }

    fromVector(x1, state_);

    // | ------------------- ground contact ------------------- |

    state_.on_ground = false;

    if (rb_params_.ground_contact) {

      const double surface_z = rb_params_.water_surface_is_solid ? env.landingHeight(state_.position(0), state_.position(1))
                                                                 : env.groundHeight(state_.position(0), state_.position(1));

      const double lowest_point_z = state_.position(2) - rb_params_.contact_offset;

      if (lowest_point_z < surface_z) {

        state_.position(2) = surface_z + rb_params_.contact_offset;

        if (state_.velocity(2) < 0) {
          state_.velocity(2) = 0;
        }

        state_.velocity.head<2>() *= std::exp(-rb_params_.ground_friction * dt);
        state_.angular_velocity *= std::exp(-rb_params_.ground_angular_damping * dt);

        state_.on_ground = true;
      }
    }

    state_.acceleration = (state_.velocity - velocity_before) / dt;

    external_force_world_.setZero();
    external_torque_body_.setZero();
  }

  RigidBodyState getState() const override {
    return state_;
  }

  void setState(const RigidBodyState &state) override {

    state_ = state;

    // re-orthonormalize, the input might be slightly off
    state_.orientation = Eigen::Quaterniond(state.orientation).normalized().toRotationMatrix();
  }

  void addExternalWrench(const Eigen::Vector3d &force_world, const Eigen::Vector3d &torque_body) override {
    external_force_world_ += force_world;
    external_torque_body_ += torque_body;
  }

  double getMass() const override {
    return rb_params_.mass;
  }

  double getCollisionRadius() const override {
    return rb_params_.collision_radius;
  }

  const RigidBodyParams &getRigidBodyParams() const {
    return rb_params_;
  }

protected:
  /**
   * @brief the model-specific forces and torques acting on the body, excluding gravity
   *
   * Called up to 4x per step (RK4), it should not modify the model.
   */
  virtual Wrench computeWrench(const RigidBodyState &state, const Environment &env) const = 0;

  /**
   * @brief called once per step before the integration, e.g., for actuator dynamics or mass depletion
   */
  virtual void updateActuators([[maybe_unused]] const double dt, [[maybe_unused]] const Environment &env) {
  }

  /**
   * @brief scaling of the added mass, e.g., 0 out of the water, 1 fully submerged
   */
  virtual double addedMassScale([[maybe_unused]] const RigidBodyState &state, [[maybe_unused]] const Environment &env) const {
    return 1.0;
  }

  /**
   * @brief for models with time-varying mass properties (e.g., rockets)
   */
  void setMassProperties(const double mass, const Eigen::Matrix3d &inertia) {
    rb_params_.mass    = mass;
    rb_params_.inertia = inertia;
  }

  RigidBodyParams rb_params_;
  RigidBodyState  state_;

private:
  // [position (3), quaternion w x y z (4), body velocity (3), body angular velocity (3)]
  typedef Eigen::Matrix<double, 13, 1> StateVector;

  Matrix6d mass_matrix_;
  Matrix6d mass_matrix_inv_;

  Eigen::Vector3d external_force_world_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d external_torque_body_ = Eigen::Vector3d::Zero();

  void updateMassMatrix(const double added_mass_scale) {

    mass_matrix_.setZero();
    mass_matrix_.topLeftCorner<3, 3>()     = rb_params_.mass * Eigen::Matrix3d::Identity();
    mass_matrix_.bottomRightCorner<3, 3>() = rb_params_.inertia;
    mass_matrix_ += added_mass_scale * rb_params_.added_mass;

    mass_matrix_inv_ = mass_matrix_.inverse();
  }

  static StateVector toVector(const RigidBodyState &s) {

    StateVector x;

    const Eigen::Quaterniond q(s.orientation);

    x.segment<3>(0)  = s.position;
    x(3)             = q.w();
    x(4)             = q.x();
    x(5)             = q.y();
    x(6)             = q.z();
    x.segment<3>(7)  = s.orientation.transpose() * s.velocity;
    x.segment<3>(10) = s.angular_velocity;

    return x;
  }

  static void fromVector(const StateVector &x, RigidBodyState &s) {

    const Eigen::Quaterniond q = Eigen::Quaterniond(x(3), x(4), x(5), x(6)).normalized();

    s.position         = x.segment<3>(0);
    s.orientation      = q.toRotationMatrix();
    s.velocity         = s.orientation * x.segment<3>(7);
    s.angular_velocity = x.segment<3>(10);
  }

  StateVector derivative(const StateVector &x, const Environment &env) const {

    RigidBodyState s = state_; // keeps the non-integrated fields
    fromVector(x, s);

    const Eigen::Quaterniond q = Eigen::Quaterniond(x(3), x(4), x(5), x(6)).normalized();

    const Eigen::Vector3d v_body = x.segment<3>(7);
    const Eigen::Vector3d omega  = x.segment<3>(10);

    // | ---------------------- generalized force --------------------- |

    Wrench wrench = computeWrench(s, env);

    wrench.force += s.orientation.transpose() * (external_force_world_ + Eigen::Vector3d(0, 0, -rb_params_.mass * env.g));
    wrench.torque += external_torque_body_;

    Vector6d tau;
    tau << wrench.force, wrench.torque;

    // | -------------- Coriolis and centripetal terms -------------- |

    Vector6d nu;
    nu << v_body, omega;

    const Vector6d        h  = mass_matrix_ * nu;
    const Eigen::Vector3d h1 = h.head<3>();
    const Eigen::Vector3d h2 = h.tail<3>();

    Vector6d coriolis;
    coriolis << omega.cross(h1), omega.cross(h2) + v_body.cross(h1);

    const Vector6d nu_dot = mass_matrix_inv_ * (tau - coriolis);

    // | ------------------------ kinematics ------------------------ |

    const Eigen::Quaterniond q_dot_half = q * Eigen::Quaterniond(0, omega(0), omega(1), omega(2));

    StateVector dx;

    dx.segment<3>(0) = s.orientation * v_body;
    dx(3)            = 0.5 * q_dot_half.w();
    dx(4)            = 0.5 * q_dot_half.x();
    dx(5)            = 0.5 * q_dot_half.y();
    dx(6)            = 0.5 * q_dot_half.z();
    dx.segment<6>(7) = nu_dot;

    return dx;
  }
};

/**
 * @brief first-order lag, e.g., for actuators
 */
inline double firstOrderLag(const double current, const double desired, const double time_constant, const double dt) {

  if (time_constant <= 0) {
    return desired;
  }

  const double alpha = std::exp(-dt / time_constant);

  return alpha * current + (1.0 - alpha) * desired;
}

inline double clamp(const double value, const double min, const double max) {
  return std::isfinite(value) ? std::min(std::max(value, min), max) : 0.0;
}

} // namespace mrs_dynamics_simulator

#endif // MRS_DYNAMICS_SIMULATOR_CORE_RIGID_BODY_MODEL_HPP
