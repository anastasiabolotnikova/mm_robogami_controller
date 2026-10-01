#pragma once

#include <mc_control/fsm/Controller.h>
#include <mc_control/fsm/State.h>
#include <mc_tasks/TransformTask.h>

#include <map>
#include <vector>

/** Automatically drives a frame through a fixed sequence of waypoints (world-frame position
 * offsets from the pose at start()), advancing to the next one once the task error drops below
 * convergenceThreshold_. Completes (outputs "OK") after looping through the full sequence
 * maxLoops_ times.
 */
struct RobogamiWaypointTour : mc_control::fsm::State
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
  /** World-frame position offsets [m] from the pose at start(), visited in order and looped */
  std::vector<Eigen::Vector3d> waypoints_ = {
      {0.05, 0.0, 0.0}, {0.0, 0.05, 0.0}, {-0.05, 0.0, 0.0}, {0.0, -0.05, 0.0}};
  /** Task error norm below which the current waypoint is considered reached */
  double convergenceThreshold_ = 0.02;
  /** Number of full loops through waypoints_ before the state completes */
  unsigned int maxLoops_ = 2;
  /** Posture task weight applied to each of postureRobots_ for the duration of this state */
  double postureWeight_ = 1.0;
  std::vector<std::string> postureRobots_ = {"robogami_1", "robogami_2", "robogami_3"};

  std::shared_ptr<mc_tasks::TransformTask> task_;
  sva::PTransformd basePose_;
  size_t visited_ = 0;
  std::map<std::string, double> savedPostureWeights_;
};
