#include "RobogamiReach.h"

#include "../HandoverRobogamiController.h"

#include <mc_rtc/gui/Point3D.h>

void RobogamiReach::configure(const mc_rtc::Configuration & config)
{
  config("controlled", controlled_);
  if(config.has("target"))
  {
    auto t = config("target");
    t("from", from_);
    t("frame", frame_);
    t("offset", offset_);
  }
  if(config.has("axis")) { axis_ = config("axis"); }
  config("axisStiffness", axisStiffness_);
  config("axisWeight", axisWeight_);
  config("stiffness", stiffness_);
  config("weight", weight_);
  config("minTime", minTime_);
  config("settleSpeed", settleSpeed_);
  config("settleTime", settleTime_);
  config("timeout", timeout_);
  config("grasp", grasp_);
  config("graspTolerance", graspTolerance_);
}

Eigen::Vector3d RobogamiReach::target(mc_control::fsm::Controller & ctl_) const
{
  auto & ctl = static_cast<HandoverRobogamiController &>(ctl_);
  if(from_ == "humanFrame")
  {
    return (sva::PTransformd(offset_) * ctl.robot().frame(frame_).position()).translation();
  }
  return ctl.ballStart().translation() + offset_;
}

void RobogamiReach::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HandoverRobogamiController &>(ctl_);
  if(from_ != "ballStart" && from_ != "humanFrame")
  {
    mc_rtc::log::error_and_throw("[{}] target from must be ballStart or humanFrame, got {}", name(), from_);
  }
  if(controlled_ == "ball" && !ctl.ballAttached())
  {
    mc_rtc::log::error_and_throw("[{}] controlled is ball but the ball is not attached", name());
  }
  auto & last = ctl.robots().robot(ctl.modules().back());
  const auto & frame = last.frame(controlled_ == "ball" ? HandoverRobogamiController::BallFrame : ctl.eeFrame());
  task_ = std::make_shared<mc_tasks::PositionTask>(frame, stiffness_, weight_);
  task_->position(target(ctl));
  ctl.solver().addTask(task_);
  if(axisWeight_ > 0.0)
  {
    axisTask_ = std::make_shared<mc_tasks::VectorOrientationTask>(last.frame(ctl.eeFrame()), Eigen::Vector3d::UnitZ(),
                                                                  axisStiffness_, axisWeight_);
    axisTask_->targetVector(axis_.normalized());
    ctl.solver().addTask(axisTask_);
  }
  ctl.logger().addLogEntry(name() + "_target", this, [this]() { return task_->position(); });
  ctl.logger().addLogEntry(name() + "_error", this, [this]() { return task_->eval().norm(); });
  if(ctl.gui())
  {
    ctl.gui()->addElement(this, {"Handover"},
                          mc_rtc::gui::Point3D(name() + " target", [this]() -> Eigen::Vector3d { return task_->position(); }));
  }
}

bool RobogamiReach::run(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HandoverRobogamiController &>(ctl_);
  if(done_) { return true; }
  task_->position(target(ctl));
  t_ += ctl.timeStep;
  double speed = task_->speed().norm();
  slowFor_ = (t_ > minTime_ && speed < settleSpeed_) ? slowFor_ + ctl.timeStep : 0.0;
  bool settled = slowFor_ >= settleTime_;
  if(!settled && t_ < timeout_) { return false; }
  done_ = true;
  double error = task_->eval().norm();
  mc_rtc::log::info("[{}] {} after {:.1f} s: {} {:.1f} mm from the target, max motor torque {:.0f}% of stall", name(),
                    settled ? "settled" : "timeout", t_, controlled_, error * 1000.0, ctl.maxTorqueStallRatio() * 100.0);
  if(grasp_)
  {
    if(error < graspTolerance_)
    {
      ctl.attachBall();
      output("OK");
    }
    else
    {
      mc_rtc::log::error("[{}] the end-effector did not reach the ball ({:.1f} mm > {:.1f} mm): not grasped", name(),
                         error * 1000.0, graspTolerance_ * 1000.0);
      output("Missed");
    }
  }
  else { output("OK"); }
  return true;
}

void RobogamiReach::teardown(mc_control::fsm::Controller & ctl)
{
  ctl.solver().removeTask(task_);
  if(axisTask_) { ctl.solver().removeTask(axisTask_); }
  ctl.logger().removeLogEntries(this);
  if(ctl.gui()) { ctl.gui()->removeElements(this); }
}

EXPORT_SINGLE_STATE("RobogamiReach", RobogamiReach)
