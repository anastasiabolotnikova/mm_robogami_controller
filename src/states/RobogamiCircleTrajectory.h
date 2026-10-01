#pragma once

#include <mc_control/fsm/Controller.h>
#include <mc_control/fsm/State.h>
#include <mc_tasks/TransformTask.h>

#include <map>
#include <vector>

/** Automatically drives a frame along a smooth circle (world XY plane, radius_, centered so the
 * circle starts at the pose at start() with zero initial offset), completing (outputs "OK") after
 * nbLoops_ full revolutions.
 */
struct RobogamiCircleTrajectory : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override;

  void start(mc_control::fsm::Controller & ctl) override;

  bool run(mc_control::fsm::Controller & ctl) override;

  void teardown(mc_control::fsm::Controller & ctl) override;

private:
  std::string robot_ = "robogami_3";
  std::string frame_ = "topCenter";
  double stiffness_ = 2.0;
  double weight_ = 500.0;
  bool controlOrientation_ = false;
  /** Circle radius [m] */
  double radius_ = 0.05;
  /** Angular velocity around the circle [rad/s] */
  double angularVelocity_ = 1.0;
  /** Number of full revolutions before the state completes */
  double nbLoops_ = 2.0;
  double postureWeight_ = 1.0;
  std::vector<std::string> postureRobots_ = {"robogami_1", "robogami_2", "robogami_3"};

  std::shared_ptr<mc_tasks::TransformTask> task_;
  sva::PTransformd basePose_;
  double t_ = 0.0;
  std::map<std::string, double> savedPostureWeights_;
};
