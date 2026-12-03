#include <gtest/gtest.h>

#include <mrs_dynamics_simulator/core/models/fixed_wing.hpp>
#include <mrs_dynamics_simulator/core/models/marine_vehicle.hpp>
#include <mrs_dynamics_simulator/core/models/rocket.hpp>

using namespace mrs_dynamics_simulator;

/* helpers //{ */

namespace
{

template <typename Model>
void simulate(Model &model, const Environment &env, const double duration, const double dt = 0.005) {

  for (double t = 0; t < duration; t += dt) {
    model.step(dt, env);
  }
}

RigidBodyState stateAt(const Eigen::Vector3d &position, const Eigen::Vector3d &velocity_world = Eigen::Vector3d::Zero()) {

  RigidBodyState state;
  state.position = position;
  state.velocity = velocity_world;

  return state;
}

Environment lakeEnvironment() {

  Environment env;

  WaterBody lake;
  lake.surface_z = 0.0;
  lake.bottom_z  = -20.0;

  env.water_bodies.push_back(lake);

  return env;
}

MarineVehicleModel::Params boatParams() {

  MarineVehicleModel::Params p;

  p.rigid_body.mass       = 55.0;
  p.rigid_body.inertia    = Eigen::Vector3d(5.0, 18.0, 20.0).asDiagonal();
  p.rigid_body.added_mass = Vector6d(5.0, 30.0, 50.0, 2.0, 7.0, 7.0).asDiagonal();

  p.waterplane_area      = 0.6;
  p.hull_height          = 0.4;
  p.keel_z               = -0.2;
  p.metacentric_height_t = 1.0;
  p.metacentric_height_l = 2.0;

  p.damping_linear << 20, 40, 400, 30, 80, 20;
  p.damping_quadratic << 10, 50, 100, 5, 10, 10;

  ThrusterParams left, right;
  left.position    = Eigen::Vector3d(-0.8, 0.4, -0.2);
  right.position   = Eigen::Vector3d(-0.8, -0.4, -0.2);
  left.max_forward = right.max_forward = 60.0;

  p.thrusters = {left, right};

  return p;
}

} // namespace

//}

/* RigidBody: torque-free rotation conserves the angular momentum //{ */

class FreeBody : public RigidBodyModel {
public:
  using RigidBodyModel::RigidBodyModel;

protected:
  Wrench computeWrench(const RigidBodyState &, const Environment &) const override {
    return Wrench();
  }
};

TEST(RigidBody, AngularMomentumConserved) {

  RigidBodyParams p;
  p.mass           = 1.0;
  p.inertia        = Eigen::Vector3d(1.0, 2.0, 3.0).asDiagonal();
  p.ground_contact = false;

  FreeBody body(p);

  RigidBodyState s;
  s.angular_velocity = Eigen::Vector3d(0.1, 1.5, 0.1); // close to the intermediate axis, tumbles
  body.setState(s);

  Environment env;
  env.g = 0.0;

  auto momentum = [&]() {
    const auto st = body.getState();
    return Eigen::Vector3d(st.orientation * p.inertia * st.angular_velocity);
  };

  const Eigen::Vector3d L0 = momentum();

  simulate(body, env, 10.0, 0.001);

  EXPECT_LT((momentum() - L0).norm(), 1e-3 * L0.norm());
}

TEST(RigidBody, FreeFallAndGroundContact) {

  RigidBodyParams p;
  p.contact_offset = 0.1;

  FreeBody body(p);
  body.setState(stateAt(Eigen::Vector3d(0, 0, 10)));

  Environment env;

  simulate(body, env, 0.5, 0.001);

  // z = 10 - 0.5 g t^2
  EXPECT_NEAR(body.getState().position(2), 10.0 - 0.5 * 9.81 * 0.25, 1e-3);
  EXPECT_NEAR(body.getState().specificForce(env.g).norm(), 0.0, 1e-6);

  simulate(body, env, 3.0, 0.001);

  EXPECT_TRUE(body.getState().on_ground);
  EXPECT_NEAR(body.getState().position(2), 0.1, 1e-6);
  EXPECT_NEAR(body.getState().specificForce(env.g)(2), 9.81, 1e-6); // resting: the accelerometer feels +g
}

//}

/* Marine: surface vessel floats at the hydrostatic equilibrium and goes forward //{ */

TEST(Marine, BoatFloats) {

  const auto  p   = boatParams();
  Environment env = lakeEnvironment();

  MarineVehicleModel boat(p);
  boat.setState(stateAt(Eigen::Vector3d(0, 0, 0.5))); // dropped from above the surface

  simulate(boat, env, 30.0);

  // equilibrium: rho * g * A * draft = m * g
  const double draft      = p.rigid_body.mass / (env.water_density * p.waterplane_area);
  const double expected_z = draft + p.keel_z;

  const auto s = boat.getState();

  EXPECT_NEAR(s.position(2), -expected_z, 1e-3);
  EXPECT_LT(s.velocity.norm(), 1e-3);
  EXPECT_FALSE(s.on_ground);
}

TEST(Marine, BoatSailsAndTurns) {

  MarineVehicleModel boat(boatParams());
  Environment        env = lakeEnvironment();

  boat.setState(stateAt(Eigen::Vector3d(0, 0, 0)));

  boat.setInput(Eigen::Vector2d(1.0, 1.0));
  simulate(boat, env, 30.0);

  auto s = boat.getState();
  EXPECT_GT(s.velocity(0), 1.0);
  EXPECT_NEAR(s.velocity(1), 0.0, 1e-6);

  // more thrust on the right side -> turns left (positive yaw rate)
  boat.setInput(Eigen::Vector2d(0.0, 1.0));
  simulate(boat, env, 2.0);

  EXPECT_GT(boat.getState().angular_velocity(2), 0.05);
}

TEST(Marine, BoatOnLandRestsOnGround) {

  MarineVehicleModel boat(boatParams());
  Environment        env; // no water at all

  boat.setState(stateAt(Eigen::Vector3d(0, 0, 1.0)));
  simulate(boat, env, 5.0);

  EXPECT_TRUE(boat.getState().on_ground);
}

TEST(Marine, PositivelyBuoyantRovRises) {

  MarineVehicleModel::Params p;

  p.rigid_body.mass       = 11.5;
  p.rigid_body.inertia    = Eigen::Vector3d(0.16, 0.16, 0.16).asDiagonal();
  p.rigid_body.added_mass = Vector6d(5.5, 12.7, 14.57, 0.12, 0.12, 0.12).asDiagonal();
  p.hull_height           = 0.254;
  p.keel_z                = -0.127;
  p.waterplane_area       = (114.8 / (1000.0 * 9.81)) / p.hull_height;
  p.center_of_buoyancy    = Eigen::Vector3d(0, 0, 0.02);
  p.damping_linear << 4.03, 6.22, 5.18, 0.07, 0.07, 0.07;
  p.damping_quadratic << 18.18, 21.66, 36.99, 1.55, 1.55, 1.55;

  MarineVehicleModel rov(p);
  Environment        env = lakeEnvironment();

  RigidBodyState s = stateAt(Eigen::Vector3d(0, 0, -5.0));
  s.orientation    = Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitX()).toRotationMatrix(); // rolled

  rov.setState(s);
  simulate(rov, env, 20.0);

  s = rov.getState();

  EXPECT_GT(s.position(2), -5.0);                                                  // rises
  EXPECT_LT(std::abs(std::atan2(s.orientation(2, 1), s.orientation(2, 2))), 0.05); // self-rights
}

//}

/* Rocket //{ */

TEST(Rocket, RestsOnPadAndLiftsOff) {

  RocketModel::Params p;
  p.rigid_body.contact_offset         = 1.0;
  p.rigid_body.water_surface_is_solid = true;

  RocketModel rocket(p);
  Environment env;

  rocket.setState(stateAt(Eigen::Vector3d(0, 0, 1.0)));

  simulate(rocket, env, 2.0);

  EXPECT_TRUE(rocket.getState().on_ground);
  EXPECT_DOUBLE_EQ(rocket.getPropellantMass(), p.propellant_mass);

  RocketModel::Input input;
  input.throttle = 1.0;
  rocket.setInput(input);

  simulate(rocket, env, 5.0);

  EXPECT_GT(rocket.getState().position(2), 20.0);
  EXPECT_LT(rocket.getPropellantMass(), p.propellant_mass);
  EXPECT_LT(rocket.getMass(), p.dry_mass + p.propellant_mass);

  // burn-out: the propellant is depleted and the thrust is gone
  simulate(rocket, env, 60.0);

  EXPECT_DOUBLE_EQ(rocket.getPropellantMass(), 0.0);
  EXPECT_DOUBLE_EQ(rocket.getThrust(), 0.0);
}

TEST(Rocket, GimbalPitches) {

  RocketModel rocket(RocketModel::Params{});
  Environment env;

  rocket.setState(stateAt(Eigen::Vector3d(0, 0, 100.0)));

  RocketModel::Input input;
  input.throttle = 0.6;
  input.gimbal_y = 1.0;
  rocket.setInput(input);

  simulate(rocket, env, 0.5);

  // the engine sits below the center of mass, gimbal_y > 0 tilts the thrust towards +x -> negative pitch torque
  EXPECT_LT(rocket.getState().angular_velocity(1), -0.01);
}

//}

/* Fixed wing //{ */

TEST(FixedWing, GlidesWithoutThrottle) {

  FixedWingModel::Params p;
  p.rigid_body.mass = 13.5;
  p.rigid_body.inertia << 0.8244, 0, 0.1204, 0, 1.135, 0, 0.1204, 0, 1.759;

  FixedWingModel plane(p);
  Environment    env;
  env.air_density = 1.2682;

  plane.setState(stateAt(Eigen::Vector3d(0, 0, 200.0), Eigen::Vector3d(25, 0, 0)));

  // the elevator trimmed for ~25 m/s: alpha_trim = 0.083 rad, delta_e = -0.11 rad
  FixedWingModel::Input input;
  input.elevator = -0.11 / p.max_elevator;
  plane.setInput(input);

  simulate(plane, env, 30.0, 0.002);

  const auto s   = plane.getState();
  const auto air = plane.getAirData(env);

  EXPECT_TRUE(s.position.allFinite());
  EXPECT_FALSE(s.on_ground);
  EXPECT_NEAR(air.alpha, 0.083, 0.01);
  EXPECT_NEAR(air.airspeed, 25.0, 2.0);

  // the glide ratio of a clean airframe is well above 1
  const double glide_ratio = s.position(0) / (200.0 - s.position(2));
  EXPECT_GT(glide_ratio, 4.0);
  EXPECT_LT(glide_ratio, 15.0);
}

TEST(FixedWing, ThrottleAndElevator) {

  FixedWingModel::Params p;
  p.rigid_body.mass = 13.5;
  p.rigid_body.inertia << 0.8244, 0, 0.1204, 0, 1.135, 0, 0.1204, 0, 1.759;

  Environment env;
  env.air_density = 1.2682;

  // a negative elevator (trailing edge up) produces a nose-up pitching rate
  FixedWingModel plane(p);
  plane.setState(stateAt(Eigen::Vector3d(0, 0, 200.0), Eigen::Vector3d(25, 0, 0)));

  FixedWingModel::Input input;
  input.throttle = 0.6;
  input.elevator = -0.5;
  plane.setInput(input);

  simulate(plane, env, 0.3, 0.002);

  // nose-up in FLU = negative rotation about body y
  EXPECT_LT(plane.getState().angular_velocity(1), -0.1);

  // a positive aileron rolls right wing down = positive rotation about body x (FLU and FRD share x)
  FixedWingModel plane2(p);
  plane2.setState(stateAt(Eigen::Vector3d(0, 0, 200.0), Eigen::Vector3d(25, 0, 0)));

  input.elevator = 0;
  input.aileron  = 0.5;
  plane2.setInput(input);

  simulate(plane2, env, 0.3, 0.002);

  EXPECT_GT(plane2.getState().angular_velocity(0), 0.1);
}

//}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
