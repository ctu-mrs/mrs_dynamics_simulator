#include <mrs_dynamics_simulator_vehicles/fixed_wing.h>

#include "common.h"

namespace mrs_dynamics_simulator_vehicles
{

using namespace mrs_dynamics_simulator;

/* defaultConfigFiles() //{ */

std::vector<std::string> FixedWing::defaultConfigFiles() const {
  return mrs_dynamics_simulator_vehicles::defaultConfigFiles("fixed_wing", model_name_);
}

//}
/* createModel() //{ */

std::shared_ptr<DynamicsModel> FixedWing::createModel() {

  FixedWingModel::Params p;

  const std::string &m = model_name_;

  loadRigidBodyParams(*param_loader_, m, p.rigid_body);

  // clang-format off
  const std::vector<std::pair<std::string, double *>> params = {
    {"geometry/wing_area", &p.wing_area},
    {"geometry/wing_span", &p.wing_span},
    {"geometry/wing_chord", &p.wing_chord},

    {"aero/lift/CL_0", &p.CL_0},
    {"aero/lift/CL_alpha", &p.CL_alpha},
    {"aero/lift/CL_q", &p.CL_q},
    {"aero/lift/CL_delta_e", &p.CL_delta_e},
    {"aero/lift/stall_M", &p.stall_M},
    {"aero/lift/stall_alpha_0", &p.stall_alpha_0},

    {"aero/drag/CD_p", &p.CD_p},
    {"aero/drag/CD_q", &p.CD_q},
    {"aero/drag/CD_delta_e", &p.CD_delta_e},
    {"aero/drag/oswald", &p.oswald},

    {"aero/pitch/Cm_0", &p.Cm_0},
    {"aero/pitch/Cm_alpha", &p.Cm_alpha},
    {"aero/pitch/Cm_q", &p.Cm_q},
    {"aero/pitch/Cm_delta_e", &p.Cm_delta_e},

    {"aero/side/CY_0", &p.CY_0},
    {"aero/side/CY_beta", &p.CY_beta},
    {"aero/side/CY_p", &p.CY_p},
    {"aero/side/CY_r", &p.CY_r},
    {"aero/side/CY_delta_a", &p.CY_delta_a},
    {"aero/side/CY_delta_r", &p.CY_delta_r},

    {"aero/roll/Cl_0", &p.Cl_0},
    {"aero/roll/Cl_beta", &p.Cl_beta},
    {"aero/roll/Cl_p", &p.Cl_p},
    {"aero/roll/Cl_r", &p.Cl_r},
    {"aero/roll/Cl_delta_a", &p.Cl_delta_a},
    {"aero/roll/Cl_delta_r", &p.Cl_delta_r},

    {"aero/yaw/Cn_0", &p.Cn_0},
    {"aero/yaw/Cn_beta", &p.Cn_beta},
    {"aero/yaw/Cn_p", &p.Cn_p},
    {"aero/yaw/Cn_r", &p.Cn_r},
    {"aero/yaw/Cn_delta_a", &p.Cn_delta_a},
    {"aero/yaw/Cn_delta_r", &p.Cn_delta_r},

    {"propulsion/prop_area", &p.prop_area},
    {"propulsion/prop_C", &p.prop_C},
    {"propulsion/motor_k", &p.motor_k},
    {"propulsion/time_constant", &p.motor_time_constant},

    {"actuators/max_aileron", &p.max_aileron},
    {"actuators/max_elevator", &p.max_elevator},
    {"actuators/max_rudder", &p.max_rudder},
    {"actuators/time_constant", &p.servo_time_constant},

    {"failsafe/elevator", &failsafe_input_.elevator},
    {"failsafe/throttle", &failsafe_input_.throttle},
  };
  // clang-format on

  for (const auto &[name, ptr] : params) {
    param_loader_->loadParam(m + "/" + name, *ptr);
  }

  if (!param_loader_->loadedSuccessfully()) {
    return nullptr;
  }

  plane_ = std::make_shared<FixedWingModel>(p);

  return plane_;
}

//}

/* initializeInterface() //{ */

bool FixedWing::initializeInterface() {

  rclcpp::SubscriptionOptions options;
  options.callback_group = cbgrp_subs_;

  sub_cmd_ = node_->create_subscription<mrs_dynamics_simulator_msgs::msg::FixedWingCmd>(
      topicName("fixed_wing_cmd"), rclcpp::SystemDefaultsQoS(),
      [this](const mrs_dynamics_simulator_msgs::msg::FixedWingCmd::ConstSharedPtr msg) {
        if (!is_initialized_) {
          return;
        }

        FixedWingModel::Input input;

        input.aileron  = msg->aileron;
        input.elevator = msg->elevator;
        input.rudder   = msg->rudder;
        input.throttle = msg->throttle;

        setInput(input);
      },
      options);

  ph_air_data_ = std::make_shared<mrs_lib::PublisherHandler<mrs_dynamics_simulator_msgs::msg::FixedWingAirData>>(node_, topicName("air_data"));

  // start with the failsafe input, i.e., trimmed for a glide
  plane_->setInput(failsafe_input_);

  return true;
}

//}

/* setInput() //{ */

void FixedWing::setInput(const FixedWingModel::Input &input) {

  if (!is_initialized_) {
    return;
  }

  {
    std::scoped_lock lock(mutex_model_);
    plane_->setInput(input);
  }

  markInputReceived();
}

//}

/* getAirData() //{ */

FixedWingModel::AirData FixedWing::getAirData() {

  std::scoped_lock lock(mutex_model_);

  return plane_->getAirData(last_env_);
}

//}

/* onInputTimeout() //{ */

void FixedWing::onInputTimeout() {
  plane_->setInput(failsafe_input_);
}

//}

/* publishCustom() //{ */

void FixedWing::publishCustom([[maybe_unused]] const RigidBodyState &state, const rclcpp::Time &stamp, const Environment &env) {

  FixedWingModel::AirData air;

  {
    std::scoped_lock lock(mutex_model_);
    air       = plane_->getAirData(env);
    last_env_ = env;
  }

  mrs_dynamics_simulator_msgs::msg::FixedWingAirData msg;

  msg.header.stamp    = stamp;
  msg.header.frame_id = body_frame_;
  msg.airspeed        = air.airspeed;
  msg.angle_of_attack = air.alpha;
  msg.sideslip        = air.beta;

  ph_air_data_->publish(msg);
}

//}

} // namespace mrs_dynamics_simulator_vehicles

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(mrs_dynamics_simulator_vehicles::FixedWing, mrs_dynamics_simulator::Vehicle)
