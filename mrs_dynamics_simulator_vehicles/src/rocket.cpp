#include <mrs_dynamics_simulator_vehicles/rocket.h>

#include "common.h"

namespace mrs_dynamics_simulator_vehicles
{

using namespace mrs_dynamics_simulator;

/* defaultConfigFiles() //{ */

std::vector<std::string> Rocket::defaultConfigFiles() const {
  return mrs_dynamics_simulator_vehicles::defaultConfigFiles("rocket", model_name_);
}

//}
/* createModel() //{ */

std::shared_ptr<DynamicsModel> Rocket::createModel() {

  RocketModel::Params p;

  const std::string &m = model_name_;

  param_loader_->loadParam(m + "/collision_radius", p.rigid_body.collision_radius);
  param_loader_->loadParam(m + "/ground_contact/offset", p.rigid_body.contact_offset);
  param_loader_->loadParam(m + "/ground_contact/water_surface_is_solid", p.rigid_body.water_surface_is_solid, true);

  param_loader_->loadParam(m + "/mass/dry", p.dry_mass);
  param_loader_->loadParam(m + "/mass/propellant", p.propellant_mass);

  Eigen::Vector3d inertia_diag;
  param_loader_->loadMatrixStatic(m + "/inertia_full", inertia_diag);
  p.inertia_full = inertia_diag.asDiagonal();

  param_loader_->loadParam(m + "/engine/max_thrust", p.max_thrust);
  param_loader_->loadParam(m + "/engine/min_throttle", p.min_throttle);
  param_loader_->loadParam(m + "/engine/isp", p.isp);
  param_loader_->loadMatrixStatic(m + "/engine/position", p.engine_position);
  param_loader_->loadParam(m + "/engine/max_gimbal", p.max_gimbal);
  param_loader_->loadParam(m + "/engine/thrust_time_constant", p.thrust_time_constant);
  param_loader_->loadParam(m + "/engine/gimbal_time_constant", p.gimbal_time_constant);
  param_loader_->loadParam(m + "/roll_control/max_torque", p.max_roll_torque);

  param_loader_->loadParam(m + "/aero/reference_area", p.reference_area);
  param_loader_->loadParam(m + "/aero/side_area", p.side_area);
  param_loader_->loadParam(m + "/aero/drag_coeff_axial", p.drag_coeff_axial);
  param_loader_->loadParam(m + "/aero/drag_coeff_normal", p.drag_coeff_normal);
  param_loader_->loadParam(m + "/aero/center_of_pressure", p.center_of_pressure);

  if (!param_loader_->loadedSuccessfully()) {
    return nullptr;
  }

  rocket_ = std::make_shared<RocketModel>(p);

  return rocket_;
}

//}

/* initializeInterface() //{ */

bool Rocket::initializeInterface() {

  rclcpp::SubscriptionOptions options;
  options.callback_group = cbgrp_subs_;

  sub_cmd_ = node_->create_subscription<mrs_dynamics_simulator_msgs::msg::RocketCmd>(
      topicName("rocket_cmd"), rclcpp::SystemDefaultsQoS(),
      [this](const mrs_dynamics_simulator_msgs::msg::RocketCmd::ConstSharedPtr msg) {
        if (!is_initialized_) {
          return;
        }

        RocketModel::Input input;

        input.throttle = msg->throttle;
        input.gimbal_x = msg->gimbal_x;
        input.gimbal_y = msg->gimbal_y;
        input.roll     = msg->roll;

        setInput(input);
      },
      options);

  ph_status_ = std::make_shared<mrs_lib::PublisherHandler<mrs_dynamics_simulator_msgs::msg::RocketStatus>>(node_, topicName("status"));

  return true;
}

//}

/* setInput() //{ */

void Rocket::setInput(const RocketModel::Input &input) {

  if (!is_initialized_) {
    return;
  }

  {
    std::scoped_lock lock(mutex_model_);
    rocket_->setInput(input);
  }

  markInputReceived();
}

//}

/* getPropellantMass() //{ */

double Rocket::getPropellantMass() {

  std::scoped_lock lock(mutex_model_);

  return rocket_->getPropellantMass();
}

//}

/* getThrust() //{ */

double Rocket::getThrust() {

  std::scoped_lock lock(mutex_model_);

  return rocket_->getThrust();
}

//}

/* onInputTimeout() //{ */

void Rocket::onInputTimeout() {
  // engine cut-off
  rocket_->setInput(RocketModel::Input());
}

//}

/* publishCustom() //{ */

void Rocket::publishCustom([[maybe_unused]] const RigidBodyState &state, const rclcpp::Time &stamp, [[maybe_unused]] const Environment &env) {

  mrs_dynamics_simulator_msgs::msg::RocketStatus msg;

  {
    std::scoped_lock lock(mutex_model_);

    msg.thrust          = rocket_->getThrust();
    msg.mass            = rocket_->getMass();
    msg.propellant_mass = rocket_->getPropellantMass();
  }

  msg.header.stamp    = stamp;
  msg.header.frame_id = body_frame_;

  ph_status_->publish(msg);
}

//}

} // namespace mrs_dynamics_simulator_vehicles

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(mrs_dynamics_simulator_vehicles::Rocket, mrs_dynamics_simulator::Vehicle)
