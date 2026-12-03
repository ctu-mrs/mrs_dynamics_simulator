#include <mrs_dynamics_simulator_vehicles/marine.h>

#include "common.h"

namespace mrs_dynamics_simulator_vehicles
{

using namespace mrs_dynamics_simulator;

/* defaultConfigFiles() //{ */

std::vector<std::string> Marine::defaultConfigFiles() const {
  return mrs_dynamics_simulator_vehicles::defaultConfigFiles("marine", model_name_);
}

//}
/* createModel() //{ */

std::shared_ptr<DynamicsModel> Marine::createModel() {

  MarineVehicleModel::Params p;

  const std::string &m = model_name_;

  loadRigidBodyParams(*param_loader_, m, p.rigid_body);

  param_loader_->loadParam(m + "/hull/waterplane_area", p.waterplane_area);
  param_loader_->loadParam(m + "/hull/height", p.hull_height);
  param_loader_->loadParam(m + "/hull/keel_z", p.keel_z);
  param_loader_->loadMatrixStatic(m + "/hull/center_of_buoyancy", p.center_of_buoyancy);
  param_loader_->loadParam(m + "/hull/metacentric_height/transverse", p.metacentric_height_t, 0.0);
  param_loader_->loadParam(m + "/hull/metacentric_height/longitudinal", p.metacentric_height_l, 0.0);

  param_loader_->loadMatrixStatic(m + "/damping/linear", p.damping_linear);
  param_loader_->loadMatrixStatic(m + "/damping/quadratic", p.damping_quadratic);

  std::vector<std::string> thruster_names;
  param_loader_->loadParam(m + "/thrusters/names", thruster_names);

  for (const auto &thruster_name : thruster_names) {

    const std::string prefix = m + "/thrusters/" + thruster_name + "/";

    ThrusterParams tp;

    param_loader_->loadMatrixStatic(prefix + "position", tp.position);
    param_loader_->loadMatrixStatic(prefix + "direction", tp.direction);
    param_loader_->loadParam(prefix + "max_forward", tp.max_forward);
    param_loader_->loadParam(prefix + "max_reverse", tp.max_reverse);
    param_loader_->loadParam(prefix + "time_constant", tp.time_constant);

    if (tp.direction.norm() < 1e-6) {
      RCLCPP_ERROR(node_->get_logger(), "[%s] the thruster '%s' has a zero direction", name_.c_str(), thruster_name.c_str());
      return nullptr;
    }

    p.thrusters.push_back(tp);
  }

  if (!param_loader_->loadedSuccessfully()) {
    return nullptr;
  }

  vessel_ = std::make_shared<MarineVehicleModel>(p);

  return vessel_;
}

//}

/* initializeInterface() //{ */

bool Marine::initializeInterface() {

  rclcpp::SubscriptionOptions options;
  options.callback_group = cbgrp_subs_;

  sub_cmd_ = node_->create_subscription<mrs_dynamics_simulator_msgs::msg::ThrusterCmd>(
      topicName("thruster_cmd"), rclcpp::SystemDefaultsQoS(),
      [this](const mrs_dynamics_simulator_msgs::msg::ThrusterCmd::ConstSharedPtr msg) {
        if (!is_initialized_) {
          return;
        }

        setThrusterInput(Eigen::Map<const Eigen::VectorXd>(msg->thrusters.data(), msg->thrusters.size()));
      },
      options);

  ph_depth_ = std::make_shared<mrs_lib::PublisherHandler<std_msgs::msg::Float64>>(node_, topicName("depth"));

  RCLCPP_INFO(node_->get_logger(), "[%s] %d thrusters", name_.c_str(), int(vessel_->getThrusterCount()));

  return true;
}

//}

/* setThrusterInput() //{ */

bool Marine::setThrusterInput(const Eigen::VectorXd &thrusters) {

  if (!is_initialized_) {
    return false;
  }

  if (size_t(thrusters.size()) != vessel_->getThrusterCount()) {
    RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000, "[%s] the thruster command has %d values, expected %d", name_.c_str(),
                          int(thrusters.size()), int(vessel_->getThrusterCount()));
    return false;
  }

  {
    std::scoped_lock lock(mutex_model_);
    vessel_->setInput(thrusters);
  }

  markInputReceived();

  return true;
}

//}

/* getThrusterCount() //{ */

size_t Marine::getThrusterCount() {

  std::scoped_lock lock(mutex_model_);

  return vessel_->getThrusterCount();
}

//}

/* getThrusts() //{ */

Eigen::VectorXd Marine::getThrusts() {

  std::scoped_lock lock(mutex_model_);

  return vessel_->getThrusts();
}

//}

/* onInputTimeout() //{ */

void Marine::onInputTimeout() {
  vessel_->setInput(Eigen::VectorXd::Zero(vessel_->getThrusterCount()));
}

//}

/* publishCustom() //{ */

void Marine::publishCustom(const RigidBodyState &state, [[maybe_unused]] const rclcpp::Time &stamp, const Environment &env) {

  const auto surface = env.waterSurface(state.position(0), state.position(1));

  if (!surface) {
    return;
  }

  std_msgs::msg::Float64 msg;

  msg.data = *surface - state.position(2);

  ph_depth_->publish(msg);
}

//}

} // namespace mrs_dynamics_simulator_vehicles

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(mrs_dynamics_simulator_vehicles::Marine, mrs_dynamics_simulator::Vehicle)
