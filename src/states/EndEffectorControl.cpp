#include "EndEffectorControl.h"

void EndEffectorControl::configure(const mc_rtc::Configuration & config)
{
  config("robot", robot_);
  config("frame", frame_);
  config("stiffness", stiffness_);
  config("weight", weight_);
  config("maxError", maxError_);
  config("maxSpeed", maxSpeed_);
  config("controlOrientation", controlOrientation_);
  config("postureWeight", postureWeight_);
  config("postureRobots", postureRobots_);
}

void EndEffectorControl::start(mc_control::fsm::Controller & ctl)
{
  task_ = std::make_shared<mc_tasks::TransformTask>(ctl.robot(robot_).frame(frame_), stiffness_, weight_);
  if(!controlOrientation_)
  {
    // dimWeight is ordered [angular (3), linear (3)], zero-weighting the angular part frees orientation
    task_->dimWeight((Eigen::Vector6d() << 0, 0, 0, 1, 1, 1).finished());
  }
  ctl.solver().addTask(task_);
  safeTarget_ = task_->target();

  for(const auto & r : postureRobots_)
  {
    auto postureTask = ctl.getPostureTask(r);
    savedPostureWeights_[r] = postureTask->weight();
    postureTask->weight(postureWeight_);
  }
}

bool EndEffectorControl::run(mc_control::fsm::Controller & ctl)
{
  double errorNorm = task_->eval().norm();
  double speedNorm = task_->speed().norm();
  if(errorNorm > maxError_ || speedNorm > maxSpeed_)
  {
    mc_rtc::log::warning(
        "[{}] Target rejected: error={:.3f} (max {:.3f}) speed={:.3f} (max {:.3f}), holding last safe pose", name(),
        errorNorm, maxError_, speedNorm, maxSpeed_);
    task_->target(safeTarget_);
  }
  else
  {
    safeTarget_ = task_->target();
  }
  return false;
}

void EndEffectorControl::teardown(mc_control::fsm::Controller & ctl)
{
  ctl.solver().removeTask(task_);
  for(const auto & r : postureRobots_) { ctl.getPostureTask(r)->weight(savedPostureWeights_.at(r)); }
}

EXPORT_SINGLE_STATE("EndEffectorControl", EndEffectorControl)
