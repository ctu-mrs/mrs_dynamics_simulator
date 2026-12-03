#ifndef MRS_DYNAMICS_SIMULATOR_VEHICLE_H
#define MRS_DYNAMICS_SIMULATOR_VEHICLE_H

/* includes //{ */

#include <rclcpp/rclcpp.hpp>

#include <mrs_lib/param_loader.h>
#include <mrs_lib/transform_broadcaster.h>

#include <mrs_dynamics_simulator/core/dynamics_model.hpp>
#include <mrs_dynamics_simulator/imu_shaping_filters.h>

//}

namespace mrs_dynamics_simulator
{

/* struct VehicleCommonHandlers_t //{ */

/**
 * @brief Handlers shared by all the vehicles. Constructed once by the DynamicsSimulator node.
 */
struct VehicleCommonHandlers_t
{
  rclcpp::Node::SharedPtr                        node; ///< the simulator node, all vehicles create their topics on it
  std::shared_ptr<mrs_lib::TransformBroadcaster> transform_broadcaster;
  std::string                                    world_frame;
  std::shared_ptr<ImuShapingFilters>             imu_shaping_filters; ///< the IMU noise-shaping filters, shared by all the robots, loaded lazily
};

//}

/* struct VehiclePrivateHandlers_t //{ */

/**
 * @brief Handlers provided individually to each vehicle.
 */
struct VehiclePrivateHandlers_t
{
  std::string name;  ///< the vehicle's unique name, e.g., "uav1"
  std::string model; ///< the name of the vehicle's model, e.g., "x500", the key of its parameters

  /**
   * @brief the simulator's param loader with all the simulator's YAMLs (custom config first),
   *        to be used with copyYamls()
   */
  std::shared_ptr<mrs_lib::ParamLoader> parent_param_loader;
};

//}

/* class Vehicle //{ */

/**
 * @brief Abstract interface of a simulated vehicle type, loaded by pluginlib.
 *
 * A vehicle plugin owns a DynamicsModel and its whole ROS interface. Different vehicle types
 * therefore have completely different ROS interfaces, while the simulator treats all of them
 * the same through this interface.
 *
 * The simulator calls update() from a single thread. All the other methods can be called from
 * other threads (world plugins, ROS callbacks), the implementation has to be thread-safe.
 *
 * Most vehicle types should derive from VehicleBase, which implements the common parts.
 */
class Vehicle {

public:
  virtual ~Vehicle() = default;

  /**
   * @brief Initializes the vehicle. Called once, after constructing it by pluginlib.
   *
   * @return true if success
   */
  virtual bool initialize(const std::shared_ptr<VehicleCommonHandlers_t>  &common_handlers,
                          const std::shared_ptr<VehiclePrivateHandlers_t> &private_handlers) = 0;

  /**
   * @brief Called once per simulation step. Applies the latest inputs, steps the dynamics and publishes the outputs.
   *
   * @param dt the simulation step size [s]
   * @param sim_time the simulation time after this step
   * @param env the current environment
   */
  virtual void update(const double dt, const rclcpp::Time &sim_time, const Environment &env) = 0;

  virtual RigidBodyState getState() = 0;

  virtual void setState(const RigidBodyState &state) = 0;

  /**
   * @brief adds a wrench acting during the next simulation step only
   */
  virtual void addExternalWrench(const Eigen::Vector3d &force_world, const Eigen::Vector3d &torque_body = Eigen::Vector3d::Zero()) = 0;

  virtual double getMass() = 0;

  virtual double getCollisionRadius() = 0;

  virtual void crash() = 0;

  virtual bool hasCrashed() = 0;

  virtual std::string getName() const = 0;

  /**
   * @brief the vehicle type, e.g., "multirotor", "fixed_wing", "marine", "rocket"
   */
  virtual std::string getType() const = 0;
};

//}

} // namespace mrs_dynamics_simulator

#endif // MRS_DYNAMICS_SIMULATOR_VEHICLE_H
