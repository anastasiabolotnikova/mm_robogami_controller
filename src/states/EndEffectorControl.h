#pragma once

#include <mc_control/fsm/Controller.h>
#include <mc_control/fsm/State.h>
#include <mc_tasks/TransformTask.h>

#include <map>
#include <vector>

/** Interactively control a frame's pose via the GUI (TransformTask), with a safety clamp:
 * if the task error or speed magnitude exceeds a threshold, the target is held at the last
 * safe pose instead of being allowed to track the (presumably erroneous or too aggressive) target.
 */
struct EndEffectorControl : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override;

  void start(mc_control::fsm::Controller & ctl) override;

  bool run(mc_control::fsm::Controller & ctl) override;

  void teardown(mc_control::fsm::Controller & ctl) override;

private:
  std::string robot_ = "robogami_3";
  std::string frame_ = "topCenter";
  double stiffness_ = 2.0;
  double weight_ = 50.0;
  /** Maximum allowed task error norm (position [m] and orientation [rad] combined) */
  double maxError_ = 0.1;
  /** Maximum allowed task speed norm (linear [m/s] and angular [rad/s] combined) */
  double maxSpeed_ = 0.5;
  /** If false, orientation is not controlled (dimWeight set to 0 on the angular DoFs), leaving it free */
  bool controlOrientation_ = true;
  /** Posture task weight applied to each of \p postureRobots_ for the duration of this state */
  double postureWeight_ = 1.0;
  /** Robots whose posture task weight is lowered while this state is active, so the whole
   * kinematic chain can comply with the end-effector motion, not just \p robot_ */
  std::vector<std::string> postureRobots_ = {"robogami_1", "robogami_2", "robogami_3"};

  std::shared_ptr<mc_tasks::TransformTask> task_;
  /** Last target for which the task error/speed were within the safety thresholds */
  sva::PTransformd safeTarget_;
  /** postureRobots_'s posture task weights before entering this state, restored on teardown */
  std::map<std::string, double> savedPostureWeights_;
};
