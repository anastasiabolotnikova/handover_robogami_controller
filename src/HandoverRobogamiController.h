#pragma once

#include <mc_control/fsm/Controller.h>
#include <mc_control/mc_controller.h>
#include <mc_rbdyn/DistanceLimit.h>
#include <mc_robogami/workspace.h>
#include <mc_solver/DynamicsConstraint.h>
#include <mc_solver/KinematicsConstraint.h>
#include <mc_tasks/VectorOrientationTask.h>

#include "api.h"

#include <string>
#include <vector>

/** A robogami arm worn on the outer side of a standing human's left shin picks a ball up from the ground and hands
 * it over to the human's left hand. The human does not move. The arm is mounted along the shin so that the lowest
 * point of its workspace (mc_robogami's precomputed workspaces) is groundClearance above the
 * ground; the ball lies on the ground under that point. */
struct HandoverRobogamiController_DLLAPI HandoverRobogamiController : public mc_control::fsm::Controller
{
  HandoverRobogamiController(mc_rbdyn::RobotModulePtr rm, double dt, const mc_rtc::Configuration & config);

  bool run() override;

  void reset(const mc_control::ControllerResetData & reset_data) override;

  /** Robogami module robot names, base to tip */
  const std::vector<std::string> & modules() const { return modules_; }

  /** End-effector frame of the last module */
  const std::string & eeFrame() const { return eeFrame_; }

  /** Ball robot name, radius and where it lay on the ground at start */
  const std::string & ball() const { return ball_; }
  double ballRadius() const { return ballRadius_; }
  const sva::PTransformd & ballStart() const { return ballStart_; }

  /** Attach the ball to the end-effector where it is now (frame "ball" on the last module, which tasks can control,
   * and a collision sphere kept away from the human's hand) */
  void attachBall();
  bool ballAttached() const { return ballAttached_; }
  /** The human takes the ball: it moves with this human frame (e.g. LHandLink) from where it is now, the arm lets go
   * (the ball-hand collision limits go) */
  void giveBallToHuman(const std::string & frame);
  bool ballInHand() const { return ballInHand_; }
  /** Frame of the carried ball on the last module (after attachBall) */
  static constexpr const char * BallFrame = "ball";

  /** Let these human joints move (their URDF velocity bounds), the others stay fixed (humanFixed) */
  void freeHumanJoints(const std::vector<std::string> & joints);

  /** Security distance between the carried ball and the human's hand (ballHumanBodies): ballSecurityDistance at the
   * grasp, smaller to let the hand touch the ball */
  void setBallHandSecurityDistance(double distance);

  /** Largest |motor torque| / stall torque (0 when torque limits are disabled): the QP's torques with
   * dynamics.mode constraint, the static torques of the current pose with mode monitor */
  double maxTorqueStallRatio() const;

  /** Angle (rad) between the human's gaze (the head's x axis) and the direction from its eyes to the ball (0 without
   * gaze) */
  double gazeError() const;
  /** The human stops looking at the ball (the gaze task goes; the neck stays free) */
  void stopGaze();
  /** Eye frame on the human's head (gaze) */
  static constexpr const char * GazeFrame = "HumanEyes";

private:
  std::vector<std::string> modules_;
  std::vector<double> connectionYaw_; // deg, per module-to-module connection
  std::string eeFrame_ = "topCenter";
  std::string mountSurface_;
  std::vector<std::string> robogamiBodies_;
  std::vector<std::string> humanBodies_;
  double collisionIDist_ = 0.03, collisionSDist_ = 0.01;
  std::string ball_ = "ball";
  double ballRadius_ = 0.035;
  sva::PTransformd ballStart_ = sva::PTransformd::Identity();
  bool ballAttached_ = false;
  bool ballInHand_ = false;
  double groundZ_ = 0.0;
  /** mc_robogami's workspace of the arm, the case for this mount and its lowest point in the arm base frame */
  std::shared_ptr<const mc_robogami::Workspace> workspace_;
  std::string workspaceCase_;
  Eigen::Vector3d lowestInBase_ = Eigen::Vector3d::Zero();

  /** Human joint velocity bounds of the URDF (humanFixed zeroes them) and the human's kinematics constraint */
  std::vector<std::vector<double>> humanVl_, humanVu_;
  std::shared_ptr<mc_solver::KinematicsConstraint> humanConstraint_;
  double ballHandSecurity_ = 0.005;
  /** The human looks at the ball (gaze): the head's x axis toward the ball, neck joints only */
  std::shared_ptr<mc_tasks::VectorOrientationTask> gazeTask_;
  void startGaze();
  void updateGaze();
  /** Distance limits between the ball and the human's hand bodies, for this security distance */
  std::vector<mc_rbdyn::DistanceLimit> ballHandLimits(double security) const;

  /** A shape fitted to the workspace (workspaceShape: mc_robogami's workspace/scripts/fit_shapes.py) in the
   * GUI, next to the workspace */
  void showWorkspaceShape();

  /** Mount surface on the human: a copy of mountSurface shifted along the surface's x axis (up the shin) so that the
   * workspace's lowest point is groundClearance above the ground */
  void makeMount(const mc_rtc::Configuration & config);
  /** World z of the human's lowest sole surface point */
  double soleHeight() const;

  /** dynamics: off (joint limits only), monitor (static motor torques computed and checked each step, not limited:
   * fast), constraint (motor torques limited in the QP: about 20 times slower) */
  enum class TorqueMode
  {
    Off,
    Monitor,
    Constraint
  };
  TorqueMode torqueMode_ = TorqueMode::Monitor;
  double stallFraction_ = 0.3;
  /** Contacts of the arm (leg closures, module stacking, mount), for the static torques */
  struct ArmContact
  {
    std::string r1, s1, r2, s2;
  };
  std::vector<ArmContact> armContacts_;
  /** Static motor torques (motorTorques_ order), the residual of their equations, and over-limit bookkeeping */
  Eigen::VectorXd staticTau_;
  double staticResidual_ = 0.0;
  bool overLimit_ = false;
  double peakTorqueStallRatio_ = 0.0;
  /** Static motor torques of the current pose: each module's gravity balanced by its motor torques and the 6D
   * wrenches of the arm's contacts (least squares, minimum norm) */
  void updateStaticTorques();
  /** Motors of a module and their stall torques (URDF effort) */
  void registerMotors(const std::string & module, const mc_rtc::Configuration & config);

  void makeSurfaceRigid(mc_rbdyn::Robot & robot, const std::string & surface, double radius);
  std::shared_ptr<mc_solver::DynamicsConstraint> moduleDynamics(const std::string & module,
                                                                const mc_rtc::Configuration & config);
  struct MotorTorque
  {
    std::string module;
    std::string joint;
    size_t jointIndex;
    double stall;
  };
  std::vector<MotorTorque> motorTorques_;
};
