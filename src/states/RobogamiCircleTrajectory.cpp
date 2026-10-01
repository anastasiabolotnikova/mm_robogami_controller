#include "RobogamiCircleTrajectory.h"

#include <cmath>

void RobogamiCircleTrajectory::configure(const mc_rtc::Configuration & config)
{
  config("robot", robot_);
  config("frame", frame_);
  config("stiffness", stiffness_);
  config("weight", weight_);
  config("controlOrientation", controlOrientation_);
  config("radius", radius_);
  config("angularVelocity", angularVelocity_);
  config("nbLoops", nbLoops_);
  config("postureWeight", postureWeight_);
  config("postureRobots", postureRobots_);
}

void RobogamiCircleTrajectory::start(mc_control::fsm::Controller & ctl)
{
  task_ = std::make_shared<mc_tasks::TransformTask>(ctl.robot(robot_).frame(frame_), stiffness_, weight_);
  if(!controlOrientation_)
  {
    task_->dimWeight((Eigen::Vector6d() << 0, 0, 0, 1, 1, 1).finished());
  }
  ctl.solver().addTask(task_);
  basePose_ = task_->target();
  t_ = 0.0;

  for(const auto & r : postureRobots_)
  {
    auto postureTask = ctl.getPostureTask(r);
    savedPostureWeights_[r] = postureTask->weight();
    postureTask->weight(postureWeight_);
  }
}

bool RobogamiCircleTrajectory::run(mc_control::fsm::Controller & ctl)
{
  t_ += ctl.solver().dt();
  double angle = angularVelocity_ * t_;
  // offset is zero at angle == 0, so the trajectory starts continuously from the current pose
  Eigen::Vector3d offset(radius_ * (std::cos(angle) - 1.0), radius_ * std::sin(angle), 0.0);
  task_->target(sva::PTransformd(basePose_.rotation(), basePose_.translation() + offset));

  if(angle >= nbLoops_ * 2 * mc_rtc::constants::PI)
  {
    output("OK");
    return true;
  }
  return false;
}

void RobogamiCircleTrajectory::teardown(mc_control::fsm::Controller & ctl)
{
  ctl.solver().removeTask(task_);
  for(const auto & r : postureRobots_) { ctl.getPostureTask(r)->weight(savedPostureWeights_.at(r)); }
}

EXPORT_SINGLE_STATE("RobogamiCircleTrajectory", RobogamiCircleTrajectory)
