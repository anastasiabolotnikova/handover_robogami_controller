#pragma once

#include <mc_control/fsm/State.h>

#include <map>
#include <string>
#include <vector>

/** The human goes to a posture: these human joints are freed and get posture targets (e.g. the torso and the head
 * straight); the other human joints keep their posture targets (e.g. the arm holding the ball). The gaze stops.
 * Output "OK" once the joints settle (or at timeout); the posture task then holds the pose.
 *
 * - posture: {joint: angle} targets (joints freed)
 * - stiffness: human posture task stiffness in this state
 * - stopGaze: the human stops looking at the ball (default true: the head can go straight) */
struct HumanPosture : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override;
  void start(mc_control::fsm::Controller & ctl) override;
  bool run(mc_control::fsm::Controller & ctl) override;
  void teardown(mc_control::fsm::Controller &) override {}

private:
  std::map<std::string, std::vector<double>> posture_;
  double stiffness_ = 3.0;
  bool stopGaze_ = true;
  double minTime_ = 0.5;
  double settleJointSpeed_ = 0.005; // rad/s
  double settleTime_ = 0.3;
  double timeout_ = 15.0;
  double t_ = 0.0;
  double slowFor_ = 0.0;
};
