#ifndef MRS_DYNAMICS_SIMULATOR_VEHICLES_ROCKET_H
#define MRS_DYNAMICS_SIMULATOR_VEHICLES_ROCKET_H

/* includes //{ */

#include <mrs_dynamics_simulator/vehicle_base.h>
#include <mrs_dynamics_simulator/core/models/rocket.hpp>
#include <mrs_dynamics_simulator_msgs/msg/rocket_cmd.hpp>
#include <mrs_dynamics_simulator_msgs/msg/rocket_status.hpp>

//}

namespace mrs_dynamics_simulator_vehicles
{

using namespace mrs_dynamics_simulator;

/* class Rocket //{ */

/**
 * @brief Rocket with a gimballed throttleable engine.
 *
 * ROS interface (in addition to the common odom, imu, on_ground):
 *   * ~/<name>/rocket_cmd (in)  mrs_dynamics_simulator_msgs/RocketCmd
 *   * ~/<name>/status     (out) mrs_dynamics_simulator_msgs/RocketStatus, thrust and remaining propellant
 */
class Rocket : public VehicleBase {

public:
  std::string getType() const override {
    return "rocket";
  }

  // | ------- the type-specific API, e.g., for the robot plugins ------- |

  /**
   * @brief sets the throttle, the gimbal and the roll control, the same as receiving the rocket_cmd, thread-safe
   */
  void setInput(const RocketModel::Input &input);

  double getPropellantMass();

  double getThrust();

protected:
  std::vector<std::string> defaultConfigFiles() const override;

  std::shared_ptr<DynamicsModel> createModel() override;

  bool initializeInterface() override;

  void onInputTimeout() override;

  void publishCustom(const RigidBodyState &state, const rclcpp::Time &stamp, const Environment &env) override;

private:
  std::shared_ptr<RocketModel> rocket_;

  rclcpp::Subscription<mrs_dynamics_simulator_msgs::msg::RocketCmd>::SharedPtr sub_cmd_;

  std::shared_ptr<mrs_lib::PublisherHandler<mrs_dynamics_simulator_msgs::msg::RocketStatus>> ph_status_;
};

//}

} // namespace mrs_dynamics_simulator_vehicles

#endif // MRS_DYNAMICS_SIMULATOR_VEHICLES_ROCKET_H
