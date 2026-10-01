#include "RobogamiEEControl.h"

void RobogamiEEControl::configure(const mc_rtc::Configuration & config)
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

void RobogamiEEControl::start(mc_control::fsm::Controller & ctl)
{
  task_ = std::make_shared<mc_tasks::TransformTask>(ctl.robot(robot_).frame(frame_), stiffness_, weight_);
  if(!controlOrientation_)
  {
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

bool RobogamiEEControl::run(mc_control::fsm::Controller & ctl)
{
  double errorNorm = task_->eval().norm();
  double speedNorm = task_->speed().norm();
  if(errorNorm > maxError_ || speedNorm > maxSpeed_)
  {
    mc_rtc::log::warning(
        "[{}] Target rejected: error={:.3f} (max {:.3f}) speed={:.3f} (max {:.3f}), freezing at current pose", name(),
        errorNorm, maxError_, speedNorm, maxSpeed_);
    safeTarget_ = task_->frame().position();
    task_->target(safeTarget_);
  }
  else
  {
    safeTarget_ = task_->target();
  }
  return false;
}

void RobogamiEEControl::teardown(mc_control::fsm::Controller & ctl)
{
  ctl.solver().removeTask(task_);
  for(const auto & r : postureRobots_) { ctl.getPostureTask(r)->weight(savedPostureWeights_.at(r)); }
}

EXPORT_SINGLE_STATE("RobogamiEEControl", RobogamiEEControl)
