#include "HumanTakeBall.h"

#include "../HandoverRobogamiController.h"

void HumanTakeBall::configure(const mc_rtc::Configuration & config)
{
  config("frame", frame_);
  config("duration", duration_);
}

void HumanTakeBall::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HandoverRobogamiController &>(ctl_);
  if(!ctl.ballAttached()) { mc_rtc::log::error_and_throw("[{}] the arm does not hold the ball", name()); }
  ctl.giveBallToHuman(frame_);
}

bool HumanTakeBall::run(mc_control::fsm::Controller & ctl)
{
  t_ += ctl.timeStep;
  if(t_ < duration_) { return false; }
  output("OK");
  return true;
}

EXPORT_SINGLE_STATE("HumanTakeBall", HumanTakeBall)
