#pragma once

#include <mc_control/fsm/State.h>

#include <string>

/** The human takes the ball the arm holds: from now on the ball moves with the human's hand frame (where it is when
 * the state starts), and the arm lets go of it. Output "OK" after duration (the arm and the human hold their pose).
 *
 * - frame: human frame the ball moves with (default LHandLink)
 * - duration: s before the output */
struct HumanTakeBall : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override;
  void start(mc_control::fsm::Controller & ctl) override;
  bool run(mc_control::fsm::Controller & ctl) override;
  void teardown(mc_control::fsm::Controller &) override {}

private:
  std::string frame_ = "LHandLink";
  double duration_ = 0.5;
  double t_ = 0.0;
};
