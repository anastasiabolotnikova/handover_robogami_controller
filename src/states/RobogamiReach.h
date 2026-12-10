#pragma once

#include <mc_control/fsm/State.h>
#include <mc_tasks/PositionTask.h>
#include <mc_tasks/VectorOrientationTask.h>

#include <Eigen/Core>
#include <string>

/** Moves a point of the arm to a target and waits until it settles (or times out).
 *
 * - controlled: "ee" (the last module's end-effector frame) or "ball" (the carried ball, after a grasp)
 * - target: {from: ballStart, offset: [x, y, z]} (world offset from where the ball lay at start) or
 *   {from: humanFrame, frame: <human frame>, offset: [x, y, z]} (offset in that frame)
 * - axis, axisStiffness, axisWeight: optional end-effector axis (its z, out of the arm) target direction in the world
 * - grasp: attach the ball at the end if the error is below graspTolerance (output "OK", else "Missed")
 *
 * Without a grasp the output is "OK". The task stays until the state is torn down, so a last state holds the arm
 * where it settled. */
struct RobogamiReach : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override;
  void start(mc_control::fsm::Controller & ctl) override;
  bool run(mc_control::fsm::Controller & ctl) override;
  void teardown(mc_control::fsm::Controller & ctl) override;

private:
  std::string controlled_ = "ee";
  std::string from_ = "ballStart";
  std::string frame_;
  Eigen::Vector3d offset_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d axis_ = Eigen::Vector3d(0., 0., -1.);
  double axisStiffness_ = 2.0;
  double axisWeight_ = 0.0;
  double stiffness_ = 10.0;
  double weight_ = 1000.0;
  double minTime_ = 0.5;
  double settleSpeed_ = 0.002;
  double settleTime_ = 0.3;
  double timeout_ = 10.0;
  bool grasp_ = false;
  double graspTolerance_ = 0.01;

  std::shared_ptr<mc_tasks::PositionTask> task_;
  std::shared_ptr<mc_tasks::VectorOrientationTask> axisTask_;
  double t_ = 0.0;
  double slowFor_ = 0.0;
  bool done_ = false;

  Eigen::Vector3d target(mc_control::fsm::Controller & ctl) const;
};
