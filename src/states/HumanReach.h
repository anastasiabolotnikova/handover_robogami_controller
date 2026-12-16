#pragma once

#include <mc_control/fsm/State.h>
#include <mc_rbdyn/DistanceLimit.h>
#include <mc_tasks/PositionTask.h>

#include <Eigen/Core>
#include <map>
#include <string>
#include <vector>

/** The human reaches for the ball the arm holds: some human joints are freed (e.g. the waist and the left arm, the
 * others stay fixed) and a point of the hand (palm) is driven to the ball's center. The ball-hand collision constraint,
 * with security distance touchDistance, stops the hand on the ball's surface. The arm holds the ball where it is.
 *
 * - joints: human joints free to move
 * - frame, offset: hand point (offset in that human frame), made a frame named palmFrame
 * - jointRanges: {joint: [lower, upper]} narrower human joint limits in this state (e.g. the waist bending only to
 *   the left and forward)
 * - postureTarget: {joint: angle} human posture targets in this state (e.g. a lean): the hand task takes the
 *   joints it needs, the posture the remaining freedom
 * - postureJointWeights: human posture task joint weights, e.g. high on Torso_1/Torso_2 to bend sideways rather than
 *   forward or twist
 * - selfCollisions: [[body, body], ...] human-human pairs kept selfSecurityDistance apart (hand against leg, ...)
 *
 * - touchTolerance: m; if set (>= 0), the state also ends once the hand-ball distance stays within touchDistance +
 *   touchTolerance for settleTime (the hand is on the ball; the waist may still creep)
 *
 * Output "OK" once the hand and the freed joints settle, or the hand touches (touchTolerance), or at timeout; the human's and the modules' posture targets
 * are then set to the pose reached, and the tasks stay until teardown, so a last state holds the pose. */
struct HumanReach : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override;
  void start(mc_control::fsm::Controller & ctl) override;
  bool run(mc_control::fsm::Controller & ctl) override;
  void teardown(mc_control::fsm::Controller & ctl) override;

private:
  std::vector<std::string> joints_;
  std::string frame_ = "LHandLink";
  std::string palmFrame_ = "LPalm";
  Eigen::Vector3d offset_ = Eigen::Vector3d::Zero();
  double stiffness_ = 5.0;
  double weight_ = 1000.0;
  double touchDistance_ = 0.002;
  double touchTolerance_ = -1.0;
  double touchedFor_ = 0.0;
  std::map<std::string, double> postureJointWeights_;
  std::map<std::string, std::array<double, 2>> jointRanges_;
  std::map<std::string, std::vector<double>> postureTarget_;
  std::vector<std::array<std::string, 2>> selfCollisions_;
  double selfInteractionDistance_ = 0.03;
  double selfSecurityDistance_ = 0.01;
  double holdStiffness_ = 10.0;
  double holdWeight_ = 1000.0;
  double minTime_ = 0.5;
  double settleSpeed_ = 0.002;
  double settleTime_ = 0.3;
  double settleJointSpeed_ = 0.005; // rad/s, every freed human joint
  double timeout_ = 15.0;

  std::shared_ptr<mc_tasks::PositionTask> task_;
  std::shared_ptr<mc_tasks::PositionTask> holdTask_;
  std::vector<mc_rbdyn::DistanceLimit> selfLimits_;
  double t_ = 0.0;
  double slowFor_ = 0.0;
  bool done_ = false;

  /** Distance from the hand point to the ball's surface (m) */
  double touchGap(mc_control::fsm::Controller & ctl) const;
  /** Distance between the hand's collision hull (convex named handConvex, default: frame) and the ball (m), as the
   * collision constraint sees it: 0 when touching */
  double handBallDistance(mc_control::fsm::Controller & ctl) const;
  std::string handConvex_;
};
