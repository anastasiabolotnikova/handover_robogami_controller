#include "HumanPosture.h"

#include "../HandoverRobogamiController.h"

void HumanPosture::configure(const mc_rtc::Configuration & config)
{
  if(config.has("posture"))
  {
    for(const auto & [j, a] : config("posture").operator std::map<std::string, double>()) { posture_[j] = {a}; }
  }
  config("stiffness", stiffness_);
  config("stopGaze", stopGaze_);
  config("minTime", minTime_);
  config("settleJointSpeed", settleJointSpeed_);
  config("settleTime", settleTime_);
  config("timeout", timeout_);
}

void HumanPosture::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HandoverRobogamiController &>(ctl_);
  if(posture_.empty()) { mc_rtc::log::error_and_throw("[{}] posture: no joint targets", name()); }
  if(stopGaze_) { ctl.stopGaze(); }
  std::vector<std::string> joints;
  for(const auto & [j, _] : posture_) { joints.push_back(j); }
  ctl.freeHumanJoints(joints);
  auto posture = ctl.getPostureTask(ctl.robot().name());
  posture->stiffness(stiffness_);
  posture->target(posture_);
}

bool HumanPosture::run(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HandoverRobogamiController &>(ctl_);
  if(!output().empty()) { return true; }
  t_ += ctl.timeStep;
  const auto & h = ctl.robot();
  double speed = 0.0;
  for(const auto & [j, _] : posture_) { speed = std::max(speed, std::abs(h.mbc().alpha[h.jointIndexByName(j)][0])); }
  slowFor_ = (t_ > minTime_ && speed < settleJointSpeed_) ? slowFor_ + ctl.timeStep : 0.0;
  bool settled = slowFor_ >= settleTime_;
  if(!settled && t_ < timeout_) { return false; }
  double err = 0.0;
  for(const auto & [j, q] : posture_) { err = std::max(err, std::abs(h.mbc().q[h.jointIndexByName(j)][0] - q[0])); }
  mc_rtc::log::info("[{}] {} after {:.1f} s: largest joint error {:.1f} deg", name(), settled ? "settled" : "timeout",
                    t_, err * 180.0 / M_PI);
  output("OK");
  return true;
}

EXPORT_SINGLE_STATE("HumanPosture", HumanPosture)
