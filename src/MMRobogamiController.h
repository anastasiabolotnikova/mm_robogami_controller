#pragma once

#include <mc_control/mc_controller.h>
#include <mc_control/fsm/Controller.h>
#include <mc_solver/DynamicsConstraint.h>

#include "api.h"

struct MMRobogamiController_DLLAPI MMRobogamiController : public mc_control::fsm::Controller
{
  MMRobogamiController(mc_rbdyn::RobotModulePtr rm, double dt, const mc_rtc::Configuration & config);

  bool run() override;

  void reset(const mc_control::ControllerResetData & reset_data) override;

private:
  /** Torque limits (config "dynamics"): replace the robot's surface by a gripper surface that transmits a full wrench */
  void makeSurfaceRigid(mc_rbdyn::Robot & robot, const std::string & surface, double radius);
  /** Torque limits: motors at stallTorqueFraction of their URDF effort (stall torque), passive joints unactuated,
   * enforced by a dynamics constraint on the module (also joint position and velocity limits) */
  std::shared_ptr<mc_solver::DynamicsConstraint> moduleDynamics(const std::string & module,
                                                                const mc_rtc::Configuration & config);
  /** Log every limited motor's torque and share of stall, and show the largest in the GUI */
  void addTorqueLogging();
  struct MotorTorque
  {
    std::string module;
    std::string joint;
    size_t jointIndex;
    double stall;
  };
  std::vector<MotorTorque> motorTorques_;
};
