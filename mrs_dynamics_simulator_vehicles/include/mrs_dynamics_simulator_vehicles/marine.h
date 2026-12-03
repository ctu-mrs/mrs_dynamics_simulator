#ifndef MRS_DYNAMICS_SIMULATOR_VEHICLES_MARINE_H
#define MRS_DYNAMICS_SIMULATOR_VEHICLES_MARINE_H

/* includes //{ */

#include <mrs_dynamics_simulator/vehicle_base.h>
#include <mrs_dynamics_simulator/core/models/marine_vehicle.hpp>
#include <mrs_dynamics_simulator_msgs/msg/thruster_cmd.hpp>
#include <std_msgs/msg/float64.hpp>

//}

namespace mrs_dynamics_simulator_vehicles
{

using namespace mrs_dynamics_simulator;

/* class Marine //{ */

/**
 * @brief Marine vehicle: surface vessels and underwater vehicles, differing only in their parameters.
 *
 * ROS interface (in addition to the common odom, imu, on_ground):
 *   * ~/<name>/thruster_cmd (in)  mrs_dynamics_simulator_msgs/ThrusterCmd, normalized thruster commands
 *   * ~/<name>/depth        (out) std_msgs/Float64, depth under the water surface [m] (a pressure sensor),
 *                                 published only above a water body
 */
class Marine : public VehicleBase {

public:
  std::string getType() const override {
    return "marine";
  }

  // | ------- the type-specific API, e.g., for the robot plugins ------- |

  /**
   * @brief normalized thruster commands in [-1, 1], the same as receiving the thruster_cmd, thread-safe
   *
   * @return false when the number of the commands does not match the number of the thrusters
   */
  bool setThrusterInput(const Eigen::VectorXd &thrusters);

  size_t getThrusterCount();

  /**
   * @brief the current thrusts [N], thread-safe
   */
  Eigen::VectorXd getThrusts();

protected:
  std::vector<std::string> defaultConfigFiles() const override;

  std::shared_ptr<DynamicsModel> createModel() override;

  bool initializeInterface() override;

  void onInputTimeout() override;

  void publishCustom(const RigidBodyState &state, const rclcpp::Time &stamp, const Environment &env) override;

private:
  std::shared_ptr<MarineVehicleModel> vessel_;

  rclcpp::Subscription<mrs_dynamics_simulator_msgs::msg::ThrusterCmd>::SharedPtr sub_cmd_;

  std::shared_ptr<mrs_lib::PublisherHandler<std_msgs::msg::Float64>> ph_depth_;
};

//}

} // namespace mrs_dynamics_simulator_vehicles

#endif // MRS_DYNAMICS_SIMULATOR_VEHICLES_MARINE_H
