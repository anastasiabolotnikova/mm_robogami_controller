#include "MMRobogamiController.h"

MMRobogamiController::MMRobogamiController(mc_rbdyn::RobotModulePtr rm,
                                            double dt,
                                            const mc_rtc::Configuration & config)
: mc_control::fsm::Controller(rm, dt, config)
{
  mc_rtc::log::success("MMRobogamiController init done ");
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
