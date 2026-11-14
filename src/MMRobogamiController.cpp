#include "MMRobogamiController.h"

#include <mc_rbdyn/GripperSurface.h>
#include <mc_rtc/constants.h>
#include <mc_solver/DynamicsConstraint.h>
#include <mc_solver/KinematicsConstraint.h>

MMRobogamiController::MMRobogamiController(mc_rbdyn::RobotModulePtr rm,
                                            double dt,
                                            const mc_rtc::Configuration & config)
: mc_control::fsm::Controller(rm, dt, config)
{
  // Torque limits (see etc/MMRobogamiController.in.yaml, "dynamics")
  mc_rtc::Configuration dynamicsConfig = config("dynamics", mc_rtc::Configuration{});
  bool torqueLimits = dynamicsConfig("enabled", false);
  double rigidRadius = dynamicsConfig("rigidSurfaceRadius", 0.01);
  auto rigidSurfaces =
      dynamicsConfig("rigidSurfaces", std::vector<std::string>{"Base", "Top", "Leg2", "Leg3", "TopLeg2", "TopLeg3"});
  // Joint limits of every module (kinematics constraint), and with torque limits also motor torque limits (dynamics
  // constraint). The modules are loaded from the "robots" configuration.
  auto moduleKinematicsDamper = config("moduleKinematicsDamper", std::array<double, 3>{0.1, 0.01, 0.5});
  for(const std::string & name : config("modules", std::vector<std::string>{"robogami_1", "robogami_2", "robogami_3"}))
  {
    // Robogami joint limits, and with torque limits also motor torque limits
    if(torqueLimits)
    {
      for(const auto & surface : rigidSurfaces) { makeSurfaceRigid(robots().robot(name), surface, rigidRadius); }
      constraints_.push_back(moduleDynamics(name, dynamicsConfig));
    }
    else
    {
      constraints_.push_back(std::make_shared<mc_solver::KinematicsConstraint>(robots(), robots().robotIndex(name), dt,
                                                                               moduleKinematicsDamper));
    }
    solver().addConstraintSet(*constraints_.back());
  }
  if(torqueLimits) { addTorqueLogging(); }
  else
  {
    mc_rtc::log::info("MMRobogamiController: torque limits disabled (dynamics/enabled is false)");
  }
  mc_rtc::log::success("MMRobogamiController init done");
}

bool MMRobogamiController::run()
{
  return mc_control::fsm::Controller::run();
}

void MMRobogamiController::reset(const mc_control::ControllerResetData & reset_data)
{
  mc_control::fsm::Controller::reset(reset_data);

  // Position each module's Base surface on top of the previous module's Top surface
  auto placeOnTop = [this](const std::string & bottom, const std::string & top)
  {
    auto & bottomRobot = robots().robot(bottom);
    auto & topRobot = robots().robot(top);
    sva::PTransformd X_0_s1 = bottomRobot.surface("Top").X_0_s(bottomRobot);
    sva::PTransformd X_s2_b = topRobot.surface("Base").X_b_s().inv();
    sva::PTransformd X_b_r2 = topRobot.X_b1_b2(topRobot.surface("Base").bodyName(), "base");
    topRobot.posW(X_b_r2 * X_s2_b * X_0_s1);
  };
  placeOnTop("robogami_1", "robogami_2");
  placeOnTop("robogami_2", "robogami_3");

  // Place the box 20cm above the top module's plate (world-aligned, same x/y)
  Eigen::Vector3d topPos = robots().robot("robogami_3").bodyPosW("top").translation();
  Eigen::Vector3d boxPos = topPos + Eigen::Vector3d(0, 0.17, 0.15);
  robots().robot("box").posW(sva::PTransformd(boxPos));

  // Set low posture task weights for passive joints, and hide their sliders from the GUI
  for(const auto & robot : {"robogami_1", "robogami_2", "robogami_3"})
  {
    std::map<std::string, double> jointWeights = config()(robot)("posture")("jointWeights", std::map<std::string, double>{});
    auto postureTask = getPostureTask(robot);
    postureTask->jointWeights(jointWeights);
    for(const auto & jw : jointWeights) { gui()->removeElement({"Tasks", postureTask->name(), "Target"}, jw.first); }
  }
}

void MMRobogamiController::makeSurfaceRigid(mc_rbdyn::Robot & robot, const std::string & surface, double radius)
{
  // The descriptions' single-point planar surfaces can only push. A gripper surface (bilateral contact) with three
  // points around the origin, each with two opposite friction cones, transmits a full wrench, as needed for the
  // connections that are rigid in the model (closed leg chains, mounting, module stacking).
  if(!robot.hasSurface(surface))
  {
    mc_rtc::log::warning("MMRobogamiController: no surface {} on {} to make rigid", surface, robot.name());
    return;
  }
  const auto & old = robot.surface(surface);
  std::vector<sva::PTransformd> points;
  // Equilateral triangle on a circle of the given radius: the shortest lever arm is radius / 2
  for(double a : {mc_rtc::constants::PI / 2.0, mc_rtc::constants::PI * 7.0 / 6.0, mc_rtc::constants::PI * 11.0 / 6.0})
  {
    Eigen::Vector3d p(radius * std::cos(a), radius * std::sin(a), 0.0);
    points.emplace_back(Eigen::Matrix3d::Identity(), p);
    points.emplace_back(sva::RotX(mc_rtc::constants::PI), p);
  }
  robot.addSurface(std::make_shared<mc_rbdyn::GripperSurface>(surface, old.bodyName(), old.X_b_s(), old.materialName(),
                                                              points, sva::PTransformd::Identity(), 0.0),
                   false);
}

std::shared_ptr<mc_solver::DynamicsConstraint> MMRobogamiController::moduleDynamics(const std::string & module,
                                                                     const mc_rtc::Configuration & config)
{
  auto & robot = robots().robot(module);
  auto motors = config("motors", std::vector<std::string>{"l1", "l2", "l3"});
  double fraction = config("stallTorqueFraction", 0.5);
  double passiveTorque = config("passiveTorqueLimit", 0.0);
  if(fraction <= 0.0 || fraction > 1.0)
  {
    mc_rtc::log::error_and_throw("MMRobogamiController: dynamics/stallTorqueFraction must be in (0, 1], got {}", fraction);
  }
  // Torque bounds as read from the URDF (motor effort = stall torque); the floating base keeps its zero bounds
  auto & tl = robot.tl();
  auto & tu = robot.tu();
  std::vector<bool> isMotor(robot.mb().nrJoints(), false);
  for(const auto & j : motors)
  {
    auto i = robot.jointIndexByName(j);
    isMotor[i] = true;
    double stall = tu[i][0];
    motorTorques_.push_back({module, j, i, stall});
    tl[i][0] = -fraction * stall;
    tu[i][0] = fraction * stall;
    mc_rtc::log::info("MMRobogamiController: {} {} torque limited to {:.3f} Nm ({:.0f}% of {:.2f} Nm stall)", module, j, tu[i][0],
                      fraction * 100.0, stall);
  }
  // Passive joints are not actuated (passiveTorqueLimit, default 0)
  for(int i = 1; i < robot.mb().nrJoints(); ++i)
  {
    if(isMotor[i] || robot.mb().joint(i).dof() == 0) { continue; }
    for(size_t k = 0; k < tl[i].size(); ++k)
    {
      tl[i][k] = -passiveTorque;
      tu[i][k] = passiveTorque;
    }
  }
  auto damper = config("damper", std::array<double, 3>{0.1, 0.01, 0.5});
  double velocityPercent = config("velocityPercent", 0.5);
  return std::make_shared<mc_solver::DynamicsConstraint>(robots(), robot.robotIndex(), solver().dt(), damper,
                                                         velocityPercent);
}

void MMRobogamiController::addTorqueLogging()
{
  for(const auto & m : motorTorques_)
  {
    logger().addLogEntry("torque_" + m.module + "_" + m.joint,
                         [this, &m]() { return robots().robot(m.module).mbc().jointTorque[m.jointIndex][0]; });
    logger().addLogEntry("torqueStallRatio_" + m.module + "_" + m.joint,
                         [this, &m]()
                         { return std::abs(robots().robot(m.module).mbc().jointTorque[m.jointIndex][0]) / m.stall; });
  }
  gui()->addElement({"Robogami", "Torque"},
                    mc_rtc::gui::Label("Largest motor torque [% of stall]",
                                       [this]()
                                       {
                                         double r = 0.0;
                                         std::string which;
                                         for(const auto & m : motorTorques_)
                                         {
                                           double ri =
                                               std::abs(robots().robot(m.module).mbc().jointTorque[m.jointIndex][0])
                                               / m.stall;
                                           if(ri > r)
                                           {
                                             r = ri;
                                             which = m.module + "/" + m.joint;
                                           }
                                         }
                                         return fmt::format("{:.1f} ({})", 100.0 * r, which);
                                       }));
}
