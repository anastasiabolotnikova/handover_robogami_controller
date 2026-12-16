#include "HumanReach.h"

#include "../HandoverRobogamiController.h"

#include <mc_rbdyn/SCHAddon.h>
#include <mc_rtc/gui/Point3D.h>

#include <sch/CD/CD_Pair.h>

void HumanReach::configure(const mc_rtc::Configuration & config)
{
  config("joints", joints_);
  config("frame", frame_);
  handConvex_ = frame_;
  config("handConvex", handConvex_);
  config("palmFrame", palmFrame_);
  config("offset", offset_);
  config("stiffness", stiffness_);
  config("weight", weight_);
  config("touchDistance", touchDistance_);
  config("touchTolerance", touchTolerance_);
  config("postureJointWeights", postureJointWeights_);
  config("jointRanges", jointRanges_);
  if(config.has("postureTarget"))
  {
    for(const auto & [j, a] : config("postureTarget").operator std::map<std::string, double>()) { postureTarget_[j] = {a}; }
  }
  if(config.has("selfCollisions"))
  {
    for(const auto & pair : config("selfCollisions").operator std::vector<std::vector<std::string>>())
    {
      if(pair.size() != 2) { mc_rtc::log::error_and_throw("[{}] selfCollisions: pairs of bodies", name()); }
      selfCollisions_.push_back({pair[0], pair[1]});
    }
  }
  config("selfInteractionDistance", selfInteractionDistance_);
  config("selfSecurityDistance", selfSecurityDistance_);
  config("holdStiffness", holdStiffness_);
  config("holdWeight", holdWeight_);
  config("minTime", minTime_);
  config("settleSpeed", settleSpeed_);
  config("settleTime", settleTime_);
  config("settleJointSpeed", settleJointSpeed_);
  config("timeout", timeout_);
}

double HumanReach::touchGap(mc_control::fsm::Controller & ctl_) const
{
  auto & ctl = static_cast<HandoverRobogamiController &>(ctl_);
  return (ctl.robot().frame(palmFrame_).position().translation() - task_->position()).norm() - ctl.ballRadius();
}

double HumanReach::handBallDistance(mc_control::fsm::Controller & ctl_) const
{
  auto & ctl = static_cast<HandoverRobogamiController &>(ctl_);
  auto & human = ctl.robot();
  auto & last = ctl.robots().robot(ctl.modules().back());
  auto & hand = human.convex(handConvex_);
  auto & ball = last.convex(HandoverRobogamiController::BallFrame);
  sch::mc_rbdyn::transform(*hand.second, human.convexTransform(handConvex_) * human.bodyPosW(hand.first));
  sch::mc_rbdyn::transform(*ball.second,
                      last.convexTransform(HandoverRobogamiController::BallFrame) * last.bodyPosW(ball.first));
  sch::CD_Pair pair(hand.second.get(), ball.second.get());
  double d2 = pair.getDistance(); // squared, negative when penetrating
  return d2 >= 0 ? std::sqrt(d2) : -std::sqrt(-d2);
}

void HumanReach::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HandoverRobogamiController &>(ctl_);
  if(!ctl.ballAttached()) { mc_rtc::log::error_and_throw("[{}] the arm does not hold the ball", name()); }
  auto & human = ctl.robot();
  auto & last = ctl.robots().robot(ctl.modules().back());
  const auto & ball = last.frame(HandoverRobogamiController::BallFrame);

  // The arm holds the ball where it is
  holdTask_ = std::make_shared<mc_tasks::PositionTask>(ball, holdStiffness_, holdWeight_);
  holdTask_->position(ball.position().translation());
  ctl.solver().addTask(holdTask_);

  // The human: free joints, posture weights, hand against its own body, the hand allowed onto the ball
  for(const auto & [j, range] : jointRanges_)
  {
    if(!human.hasJoint(j)) { mc_rtc::log::error_and_throw("[{}] jointRanges: the human has no joint {}", name(), j); }
    auto i = human.jointIndexByName(j);
    human.ql()[i][0] = std::max(human.ql()[i][0], range[0]);
    human.qu()[i][0] = std::min(human.qu()[i][0], range[1]);
  }
  ctl.freeHumanJoints(joints_); // also makes the kinematics constraint take the new joint limits
  auto posture = ctl.getPostureTask(human.name());
  posture->jointWeights(postureJointWeights_);
  if(!postureTarget_.empty()) { posture->target(postureTarget_); }
  for(const auto & [b1, b2] : selfCollisions_)
  {
    selfLimits_.emplace_back(b1, b2, selfInteractionDistance_, selfSecurityDistance_, 0., std::nullopt,
                             std::vector<std::string>{});
  }
  if(!selfLimits_.empty()) { ctl.addDistanceLimits(human.name(), human.name(), selfLimits_); }
  ctl.setBallHandSecurityDistance(touchDistance_);

  // Hand point to the ball's center: the ball-hand constraint stops it on the surface
  if(!human.hasFrame(palmFrame_)) { human.makeFrame(palmFrame_, human.frame(frame_), sva::PTransformd(offset_)); }
  task_ = std::make_shared<mc_tasks::PositionTask>(human.frame(palmFrame_), stiffness_, weight_);
  task_->position(ball.position().translation());
  ctl.solver().addTask(task_);

  if(!human.hasConvex(handConvex_)) { mc_rtc::log::error_and_throw("[{}] the human has no convex {}", name(), handConvex_); }
  ctl.logger().addLogEntry(name() + "_touchGap", this, [this, &ctl]() { return touchGap(ctl); });
  ctl.logger().addLogEntry(name() + "_handBallDistance", this, [this, &ctl]() { return handBallDistance(ctl); });
  if(ctl.gui())
  {
    ctl.gui()->addElement(this, {"Handover"},
                          mc_rtc::gui::Point3D(name() + " hand point",
                                               [this, &human]() -> Eigen::Vector3d
                                               { return human.frame(palmFrame_).position().translation(); }));
  }
  mc_rtc::log::info("[{}] hand {:.0f} mm from the ball (palm center {:.0f} mm from its surface)", name(),
                    handBallDistance(ctl) * 1000.0, touchGap(ctl) * 1000.0);
}

bool HumanReach::run(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HandoverRobogamiController &>(ctl_);
  if(done_) { return true; }
  task_->position(ctl.robots().robot(ctl.modules().back()).frame(HandoverRobogamiController::BallFrame).position().translation());
  t_ += ctl.timeStep;
  // Settled: the hand and every freed human joint still (the hand can stop, arm stretched, while the waist still leans)
  const auto & h = ctl.robot();
  double jointSpeed = 0.0;
  for(const auto & j : joints_) { jointSpeed = std::max(jointSpeed, std::abs(h.mbc().alpha[h.jointIndexByName(j)][0])); }
  slowFor_ = (t_ > minTime_ && task_->speed().norm() < settleSpeed_ && jointSpeed < settleJointSpeed_)
                 ? slowFor_ + ctl.timeStep
                 : 0.0;
  bool settled = slowFor_ >= settleTime_;
  bool touching = touchTolerance_ >= 0.0 && handBallDistance(ctl) < touchDistance_ + touchTolerance_;
  touchedFor_ = (t_ > minTime_ && touching) ? touchedFor_ + ctl.timeStep : 0.0;
  bool touched = touchedFor_ >= settleTime_;
  if(!settled && !touched && t_ < timeout_) { return false; }
  done_ = true;
  // Hold the pose reached: the human's and the modules' posture targets at the current configurations (the tasks
  // stay while this state does)
  ctl.getPostureTask(ctl.robot().name())->reset();
  for(const auto & m : ctl.modules()) { ctl.getPostureTask(m)->reset(); }
  const auto & human = ctl.robot();
  auto q = [&human](const char * j)
  { return human.hasJoint(j) ? human.mbc().q[human.jointIndexByName(j)][0] : 0.0; };
  mc_rtc::log::info("[{}] {} after {:.1f} s: hand {:.1f} mm from the ball (palm center {:.1f} mm from its surface); waist Torso_0 {:.1f} deg (lateral, "
                    "negative: to the left), Torso_1 {:.1f} deg (forward), Torso_2 {:.1f} deg (twist); max motor "
                    "torque {:.0f}% of stall",
                    name(), settled ? "settled" : touched ? "touched" : "timeout", t_, handBallDistance(ctl) * 1000.0, touchGap(ctl) * 1000.0,
                    q("Torso_0") * 180.0 / M_PI,
                    q("Torso_1") * 180.0 / M_PI, q("Torso_2") * 180.0 / M_PI, ctl.maxTorqueStallRatio() * 100.0);
  output("OK");
  return true;
}

void HumanReach::teardown(mc_control::fsm::Controller & ctl)
{
  // Also called from the controller's destructor (the last state): only the solver, logger and GUI here
  ctl.solver().removeTask(task_);
  ctl.solver().removeTask(holdTask_);
  ctl.logger().removeLogEntries(this);
  if(ctl.gui()) { ctl.gui()->removeElements(this); }
}

EXPORT_SINGLE_STATE("HumanReach", HumanReach)
