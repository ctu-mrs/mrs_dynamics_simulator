#ifndef MRS_DYNAMICS_SIMULATOR_VEHICLES_FIXED_WING_H
#define MRS_DYNAMICS_SIMULATOR_VEHICLES_FIXED_WING_H

/* includes //{ */

#include <mrs_dynamics_simulator/vehicle_base.h>
#include <mrs_dynamics_simulator/core/models/fixed_wing.hpp>
#include <mrs_dynamics_simulator_msgs/msg/fixed_wing_cmd.hpp>
#include <mrs_dynamics_simulator_msgs/msg/fixed_wing_air_data.hpp>

//}

namespace mrs_dynamics_simulator_vehicles
{

using namespace mrs_dynamics_simulator;

/* class FixedWing //{ */

/**
 * @brief Fixed-wing aircraft.
 *
 * ROS interface (in addition to the common odom, imu, on_ground):
 *   * ~/<name>/fixed_wing_cmd  (in)  mrs_dynamics_simulator_msgs/FixedWingCmd, direct control surfaces + throttle
 *   * ~/<name>/air_data        (out) mrs_dynamics_simulator_msgs/FixedWingAirData
 */
class FixedWing : public VehicleBase {

public:
  std::string getType() const override {
    return "fixed_wing";
  }

  // | ------- the type-specific API, e.g., for the robot plugins ------- |

  /**
   * @brief sets the control surfaces and the throttle, the same as receiving the fixed_wing_cmd, thread-safe
   */
  void setInput(const FixedWingModel::Input &input);

  /**
   * @brief airspeed, angle of attack and sideslip, thread-safe
   */
  FixedWingModel::AirData getAirData();

protected:
  std::vector<std::string> defaultConfigFiles() const override;

  std::shared_ptr<DynamicsModel> createModel() override;

  bool initializeInterface() override;

  void onInputTimeout() override;

  void publishCustom(const RigidBodyState &state, const rclcpp::Time &stamp, const Environment &env) override;

private:
  std::shared_ptr<FixedWingModel> plane_;

  Environment last_env_; // for computing the air data outside of the step

  // the input applied after the timeout, e.g., the elevator trim
  FixedWingModel::Input failsafe_input_;

  rclcpp::Subscription<mrs_dynamics_simulator_msgs::msg::FixedWingCmd>::SharedPtr sub_cmd_;

  std::shared_ptr<mrs_lib::PublisherHandler<mrs_dynamics_simulator_msgs::msg::FixedWingAirData>> ph_air_data_;
};

//}

} // namespace mrs_dynamics_simulator_vehicles

#endif // MRS_DYNAMICS_SIMULATOR_VEHICLES_FIXED_WING_H
