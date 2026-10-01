#include "RobogamiWaypointTour.h"

namespace
{
sva::PTransformd waypointPose(const sva::PTransformd & basePose, const Eigen::Vector3d & offset)
{
  return sva::PTransformd(basePose.rotation(), basePose.translation() + offset);
}
} // namespace

void RobogamiWaypointTour::configure(const mc_rtc::Configuration & config)
{
  config("robot", robot_);
  config("frame", frame_);
  config("stiffness", stiffness_);
  config("weight", weight_);
  config("controlOrientation", controlOrientation_);
  config("waypoints", waypoints_);
  config("convergenceThreshold", convergenceThreshold_);
  config("maxLoops", maxLoops_);
  config("postureWeight", postureWeight_);
  config("postureRobots", postureRobots_);
}

void RobogamiWaypointTour::start(mc_control::fsm::Controller & ctl)
{
  task_ = std::make_shared<mc_tasks::TransformTask>(ctl.robot(robot_).frame(frame_), stiffness_, weight_);
  if(!controlOrientation_)
  {
    task_->dimWeight((Eigen::Vector6d() << 0, 0, 0, 1, 1, 1).finished());
  }
  ctl.solver().addTask(task_);
  basePose_ = task_->target();
  visited_ = 0;
  if(!waypoints_.empty()) { task_->target(waypointPose(basePose_, waypoints_[0])); }

  for(const auto & r : postureRobots_)
  {
    auto postureTask = ctl.getPostureTask(r);
    savedPostureWeights_[r] = postureTask->weight();
    postureTask->weight(postureWeight_);
  }
}

bool RobogamiWaypointTour::run(mc_control::fsm::Controller & ctl)
{
  if(waypoints_.empty())
  {
    output("OK");
    return true;
  }
  if(task_->eval().norm() < convergenceThreshold_)
  {
    ++visited_;
    if(visited_ >= waypoints_.size() * maxLoops_)
    {
      output("OK");
      return true;
    }
    size_t idx = visited_ % waypoints_.size();
    task_->target(waypointPose(basePose_, waypoints_[idx]));
    mc_rtc::log::info("[{}] Reached waypoint, moving to waypoint {}", name(), idx);
  }
  return false;
}

void RobogamiWaypointTour::teardown(mc_control::fsm::Controller & ctl)
{
  ctl.solver().removeTask(task_);
  for(const auto & r : postureRobots_) { ctl.getPostureTask(r)->weight(savedPostureWeights_.at(r)); }
}

EXPORT_SINGLE_STATE("RobogamiWaypointTour", RobogamiWaypointTour)
