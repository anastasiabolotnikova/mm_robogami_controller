#include "MMRobogamiController_Initial.h"

#include "../MMRobogamiController.h"

void MMRobogamiController_Initial::configure(const mc_rtc::Configuration & config)
{
}

void MMRobogamiController_Initial::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<MMRobogamiController &>(ctl_);
}

bool MMRobogamiController_Initial::run(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<MMRobogamiController &>(ctl_);
  output("OK");
  return true;
}

void MMRobogamiController_Initial::teardown(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<MMRobogamiController &>(ctl_);
}

EXPORT_SINGLE_STATE("MMRobogamiController_Initial", MMRobogamiController_Initial)
