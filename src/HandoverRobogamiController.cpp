#include "HandoverRobogamiController.h"

#include <mc_robogami/robogami_postures.h>
#include <mc_robogami/workspace.h>
#include <mc_control/Contact.h>
#include <mc_rbdyn/GripperSurface.h>
#include <mc_rbdyn/RobotLoader.h>
#include <mc_rbdyn/rpy_utils.h>
#include <mc_rtc/constants.h>
#include <mc_rtc/gui/Label.h>
#include <mc_rtc/io_utils.h>
#include <mc_rtc/gui/Point3D.h>
#include <mc_rtc/gui/Polyhedron.h>
#include <mc_solver/ContactConstraint.h>
#include <mc_solver/KinematicsConstraint.h>
#include <mc_tasks/PostureTask.h>
#include <mc_tasks/VectorOrientationTask.h>

#include <RBDyn/FV.h>
#include <RBDyn/ID.h>
#include <RBDyn/Jacobian.h>

#include <sch/S_Object/S_Sphere.h>

#include <Eigen/QR>

#include <algorithm>
#include <filesystem>
#include <limits>
#include <tuple>

HandoverRobogamiController::HandoverRobogamiController(mc_rbdyn::RobotModulePtr rm,
                                                       double dt,
                                                       const mc_rtc::Configuration & config)
: mc_control::fsm::Controller(rm, dt, config)
{
  std::vector<std::string> variants = config("modules");
  if(variants.empty()) { mc_rtc::log::error_and_throw("HandoverRobogamiController: modules is empty"); }
  config("eeFrame", eeFrame_);
  auto moduleKinematicsDamper = config("moduleKinematicsDamper", std::array<double, 3>{0.1, 0.01, 0.5});
  double modulePostureStiffness = config("modulePostureStiffness", 1.0);
  double modulePostureWeight = config("modulePostureWeight", 10.0);
  auto & human = robot();

  // Motor torques (see etc/HandoverRobogamiController.in.yaml, "dynamics"): monitored, limited in the QP, or off
  mc_rtc::Configuration dynamicsConfig = config("dynamics", mc_rtc::Configuration{});
  std::string mode = dynamicsConfig("enabled", true) ? dynamicsConfig("mode", std::string{"monitor"}) : "off";
  if(mode == "monitor") { torqueMode_ = TorqueMode::Monitor; }
  else if(mode == "constraint") { torqueMode_ = TorqueMode::Constraint; }
  else if(mode == "off") { torqueMode_ = TorqueMode::Off; }
  else { mc_rtc::log::error_and_throw("HandoverRobogamiController: dynamics.mode {}: monitor or constraint", mode); }
  stallFraction_ = dynamicsConfig("stallTorqueFraction", 0.3);
  bool torqueLimits = torqueMode_ == TorqueMode::Constraint;
  double rigidRadius = dynamicsConfig("rigidSurfaceRadius", 0.01);
  auto rigidSurfaces =
      dynamicsConfig("rigidSurfaces", std::vector<std::string>{"Base", "Top", "Leg2", "Leg3", "TopLeg2", "TopLeg3"});

  std::map<std::string, mc_rbdyn::RobotModulePtr> robotModules;
  std::vector<mc_control::Contact> legContacts, chainContacts;
  for(size_t i = 0; i < variants.size(); ++i)
  {
    std::string name = "robogami_" + std::to_string(i + 1);
    std::string variant = variants[i].rfind("robogami_", 0) == 0 ? variants[i] : "robogami_" + variants[i];
    auto & module = robotModules[variant];
    if(!module) { module = mc_rbdyn::RobotLoader::get_robot_module(variant); }
    loadRobot(module, name);
    modules_.push_back(name);

    if(torqueLimits)
    {
      for(const auto & surface : rigidSurfaces) { makeSurfaceRigid(robots().robot(name), surface, rigidRadius); }
      constraints_.push_back(moduleDynamics(name, dynamicsConfig));
    }
    else
    {
      constraints_.push_back(std::make_shared<mc_solver::KinematicsConstraint>(robots(), robots().robotIndex(name), dt,
                                                                               moduleKinematicsDamper));
      if(torqueMode_ == TorqueMode::Monitor) { registerMotors(name, dynamicsConfig); }
    }
    solver().addConstraintSet(*constraints_.back());
    addDistanceLimits(name, name, robots().robotModule(robots().robotIndex(name)).essentialDistanceLimits());

    legContacts.emplace_back(name, name, "Leg2", "TopLeg2");
    legContacts.emplace_back(name, name, "Leg3", "TopLeg3");

    auto postureTask = std::make_shared<mc_tasks::PostureTask>(solver(), robots().robotIndex(name),
                                                               modulePostureStiffness, modulePostureWeight);
    postureTask->name("FSM_" + postureTask->name());
    posture_tasks_[name] = postureTask;
    solver().addTask(postureTask);
  }

  // Mount on the shin, at the height that puts the workspace's lowest point groundClearance above the ground
  makeMount(config);
  if(torqueLimits) { makeSurfaceRigid(human, mountSurface_, rigidRadius); }

  for(size_t i = 0; i + 1 < modules_.size(); ++i) { chainContacts.emplace_back(modules_[i], modules_[i + 1], "Top", "Base"); }
  mc_control::Contact mountContact(human.name(), modules_.front(), mountSurface_, "Base");
  for(const auto & c : legContacts) { addContact(c); }
  for(const auto & c : chainContacts) { addContact(c); }
  addContact(mountContact);
  for(const auto & c : legContacts) { armContacts_.push_back({*c.r1, c.r1Surface, *c.r2, c.r2Surface}); }
  for(const auto & c : chainContacts) { armContacts_.push_back({*c.r1, c.r1Surface, *c.r2, c.r2Surface}); }
  armContacts_.push_back({*mountContact.r1, mountContact.r1Surface, *mountContact.r2, mountContact.r2Surface});
  auto contactId = [this](const mc_control::Contact & c)
  {
    mc_rbdyn::Contact rc(robots(), robots().robotIndex(*c.r1), robots().robotIndex(*c.r2), c.r1Surface, c.r2Surface,
                         c.friction);
    return rc.contactId(robots());
  };
  // Closures and stacking: position-type contacts; human to arm: velocity-type (as in pbvs_robogami_controller)
  auto positionContactConstraint =
      std::make_shared<mc_solver::ContactConstraint>(dt, mc_solver::ContactConstraint::ContactType::Position);
  solver().addConstraintSet(*positionContactConstraint);
  constraints_.push_back(positionContactConstraint);
  for(const auto & c : legContacts) { contact_constraint_->contactConstr()->addVirtualContact(contactId(c)); }
  for(const auto & c : chainContacts) { contact_constraint_->contactConstr()->addVirtualContact(contactId(c)); }
  positionContactConstraint->contactConstr()->addVirtualContact(contactId(mountContact));

  // The human does not move: zero joint velocity bounds (the arm can't push the human's joints either)
  humanVl_ = human.vl();
  humanVu_ = human.vu();
  if(config("humanFixed", true))
  {
    for(int i = 0; i < human.mb().nrJoints(); ++i)
    {
      for(size_t k = 0; k < human.vl()[i].size(); ++k)
      {
        human.vl()[i][k] = 0.0;
        human.vu()[i][k] = 0.0;
      }
    }
    humanConstraint_ = std::make_shared<mc_solver::KinematicsConstraint>(
        robots(), robots().robotIndex(human.name()), dt, std::array<double, 3>{0.1, 0.01, 0.5}, 1.0);
    constraints_.push_back(humanConstraint_);
    solver().addConstraintSet(*humanConstraint_);
  }

  // Collision avoidance between the arm and the human (only the arm moves: the human's joints are left out). The
  // first module is mounted on mountSurface's body, so that pair is skipped.
  robogamiBodies_ = config("robogamiBodies");
  humanBodies_ = config("humanBodies");
  config("collisionInteractionDistance", collisionIDist_);
  config("collisionSecurityDistance", collisionSDist_);
  const auto & mountBody = human.surface(mountSurface_).bodyName();
  size_t nPairs = 0;
  for(size_t i = 0; i < modules_.size(); ++i)
  {
    std::vector<mc_rbdyn::DistanceLimit> limits;
    for(const auto & b2 : humanBodies_)
    {
      if(i == 0 && b2 == mountBody) { continue; }
      for(const auto & b1 : robogamiBodies_)
      {
        limits.emplace_back(b1, b2, collisionIDist_, collisionSDist_, 0., std::nullopt, std::vector<std::string>{});
      }
    }
    nPairs += limits.size();
    addDistanceLimits(modules_[i], human.name(), limits);
  }

  // Ball, loaded here rather than in a robots entry: with a robots entry, mc_rtc's base constructor looks the main
  // robot up by its module name, which fails once MainRobot renames it
  config("ball", ball_);
  config("ballRadius", ballRadius_);
  std::vector<std::string> ballModule = config("ballModule");
  loadRobot(mc_rbdyn::RobotLoader::get_robot_module(ballModule), ball_);

  staticTau_ = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(motorTorques_.size()));
  for(size_t k = 0; k < motorTorques_.size(); ++k)
  {
    const auto & m = motorTorques_[k];
    logger().addLogEntry("torqueStallRatio_" + m.module + "_" + m.joint,
                         [this, k]()
                         {
                           const auto & m = motorTorques_[k];
                           double tau = torqueMode_ == TorqueMode::Monitor
                                            ? staticTau_[static_cast<Eigen::Index>(k)]
                                            : robots().robot(m.module).mbc().jointTorque[m.jointIndex][0];
                           return std::abs(tau) / m.stall;
                         });
  }
  logger().addLogEntry("maxTorqueStallRatio", [this]() { return maxTorqueStallRatio(); });
  if(torqueMode_ != TorqueMode::Off)
  {
    // Static torques of the current pose (with mode constraint, beside the QP's, which include dynamic torques)
    logger().addLogEntry("staticTorqueResidual", [this]() { return staticResidual_; });
    logger().addLogEntry("maxStaticTorqueStallRatio",
                         [this]()
                         {
                           double r = 0.0;
                           for(size_t k = 0; k < motorTorques_.size(); ++k)
                           {
                             r = std::max(r, std::abs(staticTau_[static_cast<Eigen::Index>(k)]) / motorTorques_[k].stall);
                           }
                           return r;
                         });
  }
  logger().addLogEntry("ballAttached", [this]() { return ballAttached_; });
  logger().addLogEntry("ballPosition", [this]() { return robots().robot(ball_).posW().translation(); });
  mc_rtc::log::success("HandoverRobogamiController init done ({} modules on {}, motor torques {}, {} collision pairs)",
                       modules_.size(), mountSurface_,
                       torqueMode_ == TorqueMode::Monitor
                           ? fmt::format("monitored ({:.0f}% of stall)", stallFraction_ * 100.0)
                           : (torqueLimits ? fmt::format("limited to {:.0f}% of stall", stallFraction_ * 100.0) : "off"),
                       nPairs);
}

double HandoverRobogamiController::soleHeight() const
{
  const auto & human = robot();
  double z = std::numeric_limits<double>::infinity();
  for(const auto & s : config()("groundSurfaces", std::vector<std::string>{"LeftFoot", "RightFoot"}))
  {
    z = std::min(z, human.surface(s).X_0_s(human).translation().z());
  }
  return z;
}

void HandoverRobogamiController::makeMount(const mc_rtc::Configuration & config)
{
  auto & human = robot();
  std::string source = config("mountSurface", std::string{"LeftShinSide"});
  double clearance = config("groundClearance", 0.05);
  // mountOffset: the mount moved out along the surface's normal (z), away from the leg (e.g. so that the base plate
  // stays out of a leg mesh that bulges past the surface point)
  double offset = config("mountOffset", 0.0);
  human.forwardKinematics();
  auto & first = robots().robot(modules_.front());
  // Pose of the first module's base when its Base surface is on a surface at X_0_s (as placed in reset)
  auto basePose = [&first](const sva::PTransformd & X_0_s)
  {
    const auto & base = first.surface("Base");
    return first.X_b1_b2(base.bodyName(), "base") * base.X_b_s().inv() * X_0_s;
  };
  sva::PTransformd X_0_s = sva::PTransformd(Eigen::Vector3d(0.0, 0.0, offset)) * human.surface(source).X_0_s(human);

  // mc_robogami's workspace of this arm, for the gravity direction in the arm base frame on this mount (sva rotations
  // map world to local coordinates); the geometric one without torque limits
  auto wsConfig = config("workspace", mc_rtc::Configuration{});
  std::vector<std::string> variants;
  for(const auto & m : modules_) { variants.push_back(robots().robot(m).module().name); }
  // workspace.arm: a named arm (e.g. B-M-S-yaw60, with turned connections), else the one for these modules
  std::string arm = wsConfig("arm", std::string{});
  workspace_ = arm.empty() ? mc_robogami::Workspace::forModules(variants, wsConfig("directory", std::string{}))
                           : mc_robogami::Workspace::forArm(arm, wsConfig("directory", std::string{}));
  if(workspace_->modules().size() != modules_.size())
  {
    mc_rtc::log::error_and_throw("HandoverRobogamiController: workspace {} has {} modules, the arm {}", workspace_->arm(),
                                 workspace_->modules().size(), modules_.size());
  }
  // Rotation of each module on the one below (deg): the workspace's unless connectionYawDeg is given
  connectionYaw_ = config("connectionYawDeg", workspace_->yaw());
  if(connectionYaw_.size() != modules_.size() - 1)
  {
    mc_rtc::log::error_and_throw("HandoverRobogamiController: connectionYawDeg needs {} angles", modules_.size() - 1);
  }
  if(connectionYaw_ != workspace_->yaw())
  {
    mc_rtc::log::warning("HandoverRobogamiController: connectionYawDeg differs from the yaw workspace {} was made with",
                         workspace_->arm());
  }
  Eigen::Vector3d gravity = basePose(X_0_s).rotation() * Eigen::Vector3d(0.0, 0.0, -1.0);
  auto dynamics = config("dynamics", mc_rtc::Configuration{});
  bool torqueLimits = dynamics("enabled", true);
  const auto & c = torqueLimits ? workspace_->caseForGravity(gravity) : workspace_->geometric();
  workspaceCase_ = c.name;
  if(torqueLimits && std::abs(workspace_->stallFraction() - static_cast<double>(dynamics("stallTorqueFraction", 0.3))) > 1e-9)
  {
    mc_rtc::log::warning("HandoverRobogamiController: the workspace was made for {:.0f}% of stall, the torque limit "
                         "here is different",
                         workspace_->stallFraction() * 100.0);
  }
  lowestInBase_ = workspace_->lowestPoint(c, -gravity);
  mc_rtc::log::info("HandoverRobogamiController: workspace {} case {}, lowest point ({:.4f}, {:.4f}, {:.4f}) m in the "
                    "arm base frame",
                    workspace_->arm(), c.name, lowestInBase_.x(), lowestInBase_.y(), lowestInBase_.z());

  auto lowestHeight = [&](const sva::PTransformd & X_0_s)
  { return (sva::PTransformd(lowestInBase_) * basePose(X_0_s)).translation().z() - soleHeight(); };
  // Shift along the surface's x axis (its rows are the local axes in world coordinates)
  Eigen::Vector3d surfaceX = X_0_s.rotation().row(0).transpose();
  if(std::abs(surfaceX.z()) < 0.1)
  {
    mc_rtc::log::error_and_throw("HandoverRobogamiController: {}'s x axis is nearly horizontal: shifting the mount "
                                 "along it can't set the workspace's height",
                                 source);
  }
  double before = lowestHeight(X_0_s);
  double shift = (clearance - before) / surfaceX.z();
  mountSurface_ = source + "Mount";
  auto & mount = human.copySurface(source, mountSurface_);
  mount.X_b_s(sva::PTransformd(Eigen::Vector3d(shift, 0.0, offset)) * mount.X_b_s());
  double after = lowestHeight(mount.X_0_s(human));
  mc_rtc::log::info("HandoverRobogamiController: arm mounted on {} shifted {:+.1f} cm along the shin and {:+.1f} cm "
                    "out of it: lowest workspace point {:.1f} cm above the ground (unshifted: {:.1f} cm)",
                    mountSurface_, shift * 100.0, offset * 100.0, after * 100.0, before * 100.0);
}

void HandoverRobogamiController::reset(const mc_control::ControllerResetData &)
{
  auto & human = robot();
  // Human posture (e.g. arms down), standing with its soles on the ground (z = 0)
  std::map<std::string, std::vector<double>> humanPosture =
      config()("humanPosture", std::map<std::string, std::vector<double>>{});
  for(const auto & [joint, q] : humanPosture) { human.mbc().q[human.jointIndexByName(joint)] = q; }
  Eigen::Vector3d rpy = config()("humanInitialRPY", Eigen::Vector3d::Zero().eval());
  Eigen::Vector3d position = config()("humanInitialPosition", Eigen::Vector3d::Zero().eval());
  human.posW(sva::PTransformd(mc_rbdyn::rpyToMat(rpy), position));
  human.forwardKinematics();
  position.z() += groundZ_ - soleHeight();
  human.posW(sva::PTransformd(mc_rbdyn::rpyToMat(rpy), position));
  human.forwardKinematics();

  // yawDeg: rotation of the top robot about the bottom surface's normal (z), as mc_robogami's workspace "yaw"
  auto placeOnTop = [this](const std::string & bottom, const std::string & bottomSurface, const std::string & top,
                           const std::string & topSurface, double yawDeg = 0.0)
  {
    auto & bottomRobot = robots().robot(bottom);
    auto & topRobot = robots().robot(top);
    sva::PTransformd X_0_s1 = sva::PTransformd(sva::RotZ(yawDeg * mc_rtc::constants::PI / 180.0))
                              * bottomRobot.surface(bottomSurface).X_0_s(bottomRobot);
    sva::PTransformd X_s2_b = topRobot.surface(topSurface).X_b_s().inv();
    sva::PTransformd X_b_r2 = topRobot.X_b1_b2(topRobot.surface(topSurface).bodyName(), "base");
    topRobot.posW(X_b_r2 * X_s2_b * X_0_s1);
  };
  // Arm start posture: mc_robogami's named posture ("compact", "mid-compact", "middle", "mid-stretched" or
  // "stretched", every module straight with its three motors at the same angle) for every module; empty: the robot
  // modules' default stance. The default stance of a long arm sticking out sideways from the shin can load the first
  // module's motors above the torque limit (4 modules: 37 % of stall); compact keeps the arm short.
  std::string initialPosture = config()("initialPosture", std::string{});
  if(!initialPosture.empty())
  {
    for(const auto & name : modules_)
    {
      auto & r = robots().robot(name);
      for(const auto & [joint, q] : mc_robogami::posture(r.module().name, initialPosture).joints)
      {
        if(r.hasJoint(joint)) { r.mbc().q[r.jointIndexByName(joint)] = q; }
      }
      r.forwardKinematics();
    }
  }
  placeOnTop(human.name(), mountSurface_, modules_.front(), "Base");
  for(size_t i = 0; i + 1 < modules_.size(); ++i)
  {
    placeOnTop(modules_[i], "Top", modules_[i + 1], "Base", connectionYaw_[i]);
    if(connectionYaw_[i] != 0.0)
    {
      mc_rtc::log::info("HandoverRobogamiController: {} on {} turned {:.1f} deg", modules_[i + 1], modules_[i],
                        connectionYaw_[i]);
    }
  }

  // Ball on the ground under the workspace's lowest point (plus ballOffset, m, in the ground plane)
  Eigen::Vector2d offset = config()("ballOffset", Eigen::Vector2d::Zero().eval());
  Eigen::Vector3d p =
      (sva::PTransformd(lowestInBase_) * robots().robot(modules_.front()).bodyPosW("base")).translation();
  ballStart_ = sva::PTransformd(Eigen::Vector3d(p.x() + offset.x(), p.y() + offset.y(), groundZ_ + ballRadius_));
  robots().robot(ball_).posW(ballStart_);
  mc_rtc::log::info("HandoverRobogamiController: lowest workspace point at ({:.3f}, {:.3f}, {:.3f}) m, ball at "
                    "({:.3f}, {:.3f}, {:.3f}) m",
                    p.x(), p.y(), p.z(), ballStart_.translation().x(), ballStart_.translation().y(),
                    ballStart_.translation().z());

  mc_control::fsm::Controller::reset({human.mbc().q});

  // Workspace boundary, lowest point and ball start in the GUI
  auto wsConfig = config()("workspace", mc_rtc::Configuration{});
  if(gui() && wsConfig("show", true))
  {
    std::array<double, 4> color = wsConfig("color", std::array<double, 4>{0.2, 0.6, 1.0, 0.25});
    mc_robogami::addWorkspaceToGui(*gui(), {"Handover"}, workspace_, workspaceCase_,
                                   [this]() { return robots().robot(modules_.front()).bodyPosW("base"); },
                                   mc_rtc::gui::Color(color[0], color[1], color[2], color[3]));
  }
  showWorkspaceShape();
  if(gui())
  {
    gui()->removeElement({"Handover"}, "Workspace lowest point");
    gui()->addElement({"Handover"}, mc_rtc::gui::Point3D("Workspace lowest point", [p]() { return p; }));
    if(torqueMode_ != TorqueMode::Off)
    {
      gui()->removeElement({"Handover"}, "Max motor torque");
      gui()->removeElement({"Handover"}, "Peak motor torque");
      gui()->addElement({"Handover"},
                        mc_rtc::gui::Label("Max motor torque",
                                           [this]() {
                                             return fmt::format("{:.1f}% of stall (limit {:.0f}%{})",
                                                                maxTorqueStallRatio() * 100.0, stallFraction_ * 100.0,
                                                                torqueMode_ == TorqueMode::Monitor ? ", static, monitored"
                                                                                                   : "");
                                           }),
                        mc_rtc::gui::Label("Peak motor torque",
                                           [this]() { return fmt::format("{:.1f}% of stall", peakTorqueStallRatio_ * 100.0); }));
    }
  }
  if(torqueMode_ != TorqueMode::Off) { updateStaticTorques(); }

  auto humanPostureTask = getPostureTask(human.name());
  humanPostureTask->target(humanPosture);

  std::map<std::string, double> jointWeights = config()("moduleJointWeights", std::map<std::string, double>{});
  for(const auto & name : modules_)
  {
    auto postureTask = getPostureTask(name);
    postureTask->reset(); // target: the start posture
    postureTask->jointWeights(jointWeights);
    if(gui())
    {
      for(const auto & jw : jointWeights) { gui()->removeElement({"Tasks", postureTask->name(), "Target"}, jw.first); }
    }
  }
  startGaze();
}

void HandoverRobogamiController::startGaze()
{
  auto gaze = config()("gaze", mc_rtc::Configuration{});
  if(!gaze("enabled", false)) { return; }
  auto & human = robot();
  std::string body = gaze("body", std::string{"HeadLink"});
  if(!human.hasBody(body))
  {
    mc_rtc::log::warning("HandoverRobogamiController: gaze disabled, the human has no {} body (a model without a neck)",
                         body);
    return;
  }
  Eigen::Vector3d eyes = gaze("eyes", Eigen::Vector3d{0.10, 0.0, 0.06});
  std::vector<std::string> joints = gaze("joints", std::vector<std::string>{"Head_1", "Head_2"});
  if(!human.hasFrame(GazeFrame)) { human.makeFrame(GazeFrame, human.frame(body), sva::PTransformd(eyes)); }
  if(humanConstraint_) { freeHumanJoints(joints); } // humanFixed: let the neck move
  gazeTask_ = std::make_shared<mc_tasks::VectorOrientationTask>(human.frame(GazeFrame), Eigen::Vector3d::UnitX(),
                                                                gaze("stiffness", 5.0), gaze("weight", 100.0));
  gazeTask_->name("HumanGaze");
  gazeTask_->selectActiveJoints(joints);
  updateGaze();
  solver().addTask(gazeTask_);
  logger().addLogEntry("gazeError", [this]() { return gazeError(); });
  if(gui())
  {
    gui()->addElement({"Handover"}, mc_rtc::gui::Label("Gaze off the ball", [this]()
                                                       { return fmt::format("{:.1f} deg", gazeError() * 180.0 / M_PI); }));
  }
}

void HandoverRobogamiController::updateGaze()
{
  if(!gazeTask_) { return; }
  Eigen::Vector3d d = robots().robot(ball_).posW().translation() - robot().frame(GazeFrame).position().translation();
  if(d.norm() > 1e-6) { gazeTask_->targetVector(d.normalized()); }
}

void HandoverRobogamiController::stopGaze()
{
  if(!gazeTask_) { return; }
  solver().removeTask(gazeTask_);
  gazeTask_.reset();
}

double HandoverRobogamiController::gazeError() const
{
  if(!gazeTask_) { return 0.0; }
  return std::acos(std::clamp(gazeTask_->actual().dot(gazeTask_->targetVector()), -1.0, 1.0));
}

bool HandoverRobogamiController::run()
{
  // The ball lies on the ground until attached, then moves with the end-effector
  auto & ball = robots().robot(ball_);
  if(ballInHand_) { ball.posW(robot().frame(BallFrame).position()); }
  else if(ballAttached_) { ball.posW(robots().robot(modules_.back()).frame(BallFrame).position()); }
  else { ball.posW(ballStart_); }
  updateGaze();
  bool ok = mc_control::fsm::Controller::run();
  if(torqueMode_ != TorqueMode::Off) { updateStaticTorques(); }
  if(torqueMode_ != TorqueMode::Off)
  {
    double ratio = maxTorqueStallRatio();
    peakTorqueStallRatio_ = std::max(peakTorqueStallRatio_, ratio);
    // Monitor: warn when a motor's static torque crosses the limit (and when it is back within it)
    if(torqueMode_ == TorqueMode::Monitor && ratio > stallFraction_ && !overLimit_)
    {
      size_t worst = 0;
      for(size_t k = 0; k < motorTorques_.size(); ++k)
      {
        if(std::abs(staticTau_[static_cast<Eigen::Index>(k)]) / motorTorques_[k].stall
           > std::abs(staticTau_[static_cast<Eigen::Index>(worst)]) / motorTorques_[worst].stall)
        {
          worst = k;
        }
      }
      mc_rtc::log::warning("HandoverRobogamiController: {}::{} static torque {:.0f}% of stall, above the {:.0f}% limit",
                           motorTorques_[worst].module, motorTorques_[worst].joint, ratio * 100.0,
                           stallFraction_ * 100.0);
      overLimit_ = true;
    }
    else if(overLimit_ && ratio <= stallFraction_)
    {
      mc_rtc::log::info("HandoverRobogamiController: motor torques back within {:.0f}% of stall (peak {:.0f}%)",
                        stallFraction_ * 100.0, peakTorqueStallRatio_ * 100.0);
      overLimit_ = false;
    }
  }
  return ok;
}

void HandoverRobogamiController::updateStaticTorques()
{
  // Unknowns: the motor torques (motorTorques_ order), then per arm contact the wrench (couple, force) that r2 applies
  // on r1 at r1's surface origin, world coordinates. Equations: every module at rest, its generalized gravity forces
  // (floating base included) = S tau + sum(J1^T w) - sum(J2^T w). The human is not in the equations (it holds the
  // mount). The leg closures are rigid (6D) contacts, so internal wrenches are not unique: minimum norm solution;
  // the motor torques are, away from singular poses.
  std::map<std::string, Eigen::Index> rowOf;
  Eigen::Index rows = 0;
  for(const auto & m : modules_)
  {
    rowOf[m] = rows;
    rows += robots().robot(m).mb().nrDof();
  }
  const auto nTau = static_cast<Eigen::Index>(motorTorques_.size());
  const Eigen::Index cols = nTau + 6 * static_cast<Eigen::Index>(armContacts_.size());
  Eigen::MatrixXd A = Eigen::MatrixXd::Zero(rows, cols);
  Eigen::VectorXd b(rows);
  for(const auto & m : modules_)
  {
    const auto & r = robots().robot(m);
    rbd::MultiBodyConfig mbc = r.mbc();
    for(auto & a : mbc.alpha) { std::fill(a.begin(), a.end(), 0.0); }
    for(auto & a : mbc.alphaD) { std::fill(a.begin(), a.end(), 0.0); }
    for(auto & f : mbc.force) { f = sva::ForceVecd::Zero(); }
    rbd::forwardVelocity(r.mb(), mbc);
    rbd::InverseDynamics id(r.mb());
    id.inverseDynamics(r.mb(), mbc);
    b.segment(rowOf[m], r.mb().nrDof()) = rbd::dofToVector(r.mb(), mbc.jointTorque);
  }
  for(Eigen::Index k = 0; k < nTau; ++k)
  {
    const auto & mt = motorTorques_[static_cast<size_t>(k)];
    const auto & r = robots().robot(mt.module);
    A(rowOf[mt.module] + r.mb().jointPosInDof(static_cast<int>(mt.jointIndex)), k) = 1.0;
  }
  for(size_t c = 0; c < armContacts_.size(); ++c)
  {
    const auto & ac = armContacts_[c];
    const auto & r1 = robots().robot(ac.r1);
    const sva::PTransformd X_0_p(Eigen::Vector3d(r1.surface(ac.s1).X_0_s(r1).translation()));
    for(const auto & [name, surface, sign] : {std::tuple{ac.r1, ac.s1, 1.0}, std::tuple{ac.r2, ac.s2, -1.0}})
    {
      if(!rowOf.count(name)) { continue; }
      const auto & r = robots().robot(name);
      rbd::Jacobian jac(r.mb(), r.surface(surface).bodyName());
      Eigen::MatrixXd full(6, r.mb().nrDof());
      jac.fullJacobian(r.mb(), jac.jacobian(r.mb(), r.mbc(), X_0_p), full);
      A.block(rowOf[name], nTau + 6 * static_cast<Eigen::Index>(c), r.mb().nrDof(), 6) += sign * full.transpose();
    }
  }
  Eigen::VectorXd x = Eigen::CompleteOrthogonalDecomposition<Eigen::MatrixXd>(A).solve(b);
  staticTau_ = x.head(nTau);
  staticResidual_ = (A * x - b).norm();
}

void HandoverRobogamiController::registerMotors(const std::string & module, const mc_rtc::Configuration & config)
{
  auto & robot = robots().robot(module);
  for(const auto & j : config("motors", std::vector<std::string>{"l1", "l2", "l3"}))
  {
    auto i = robot.jointIndexByName(j);
    motorTorques_.push_back({module, j, i, robot.tu()[i][0]});
  }
}

void HandoverRobogamiController::attachBall()
{
  if(ballAttached_) { return; }
  auto & last = robots().robot(modules_.back());
  auto & ee = last.frame(eeFrame_);
  const sva::PTransformd X_0_ball = robots().robot(ball_).posW();
  // Frame that tasks can control
  sva::PTransformd X_ee_ball = X_0_ball * ee.position().inv();
  if(last.hasFrame(BallFrame)) { last.frame(BallFrame).X_p_f(X_ee_ball); }
  else { last.makeFrame(BallFrame, ee, X_ee_ball); }
  // Collision sphere, kept away from the human's hand (only the arm moves)
  if(!last.hasConvex(BallFrame))
  {
    last.addConvex(BallFrame, ee.body(), std::make_shared<sch::S_Sphere>(ballRadius_),
                   X_0_ball * last.bodyPosW(ee.body()).inv());
    ballHandSecurity_ = config()("ballSecurityDistance", 0.005);
    addDistanceLimits(modules_.back(), robot().name(), ballHandLimits(ballHandSecurity_));
  }
  ballAttached_ = true;
  mc_rtc::log::success("HandoverRobogamiController: ball attached to {}::{}", last.name(), eeFrame_);
}

void HandoverRobogamiController::giveBallToHuman(const std::string & frame)
{
  if(ballInHand_) { return; }
  auto & human = robot();
  if(!human.hasFrame(frame)) { mc_rtc::log::error_and_throw("HandoverRobogamiController: the human has no frame {}", frame); }
  auto & hand = human.frame(frame);
  sva::PTransformd X_hand_ball = robots().robot(ball_).posW() * hand.position().inv();
  if(human.hasFrame(BallFrame)) { human.frame(BallFrame).X_p_f(X_hand_ball); }
  else { human.makeFrame(BallFrame, hand, X_hand_ball); }
  if(ballAttached_) { removeDistanceLimits(modules_.back(), human.name(), ballHandLimits(ballHandSecurity_)); }
  ballAttached_ = false;
  ballInHand_ = true;
  mc_rtc::log::success("HandoverRobogamiController: the human holds the ball ({}), the arm let go", frame);
}

std::vector<mc_rbdyn::DistanceLimit> HandoverRobogamiController::ballHandLimits(double security) const
{
  std::vector<mc_rbdyn::DistanceLimit> limits;
  for(const auto & b : config()("ballHumanBodies", std::vector<std::string>{"LHandLink"}))
  {
    limits.emplace_back(BallFrame, b, config()("ballInteractionDistance", 0.03), security, 0., std::nullopt,
                        std::vector<std::string>{});
  }
  return limits;
}

void HandoverRobogamiController::setBallHandSecurityDistance(double distance)
{
  if(!ballAttached_) { return; }
  removeDistanceLimits(modules_.back(), robot().name(), ballHandLimits(ballHandSecurity_));
  ballHandSecurity_ = distance;
  addDistanceLimits(modules_.back(), robot().name(), ballHandLimits(ballHandSecurity_));
}

void HandoverRobogamiController::freeHumanJoints(const std::vector<std::string> & joints)
{
  auto & human = robot();
  for(const auto & j : joints)
  {
    if(!human.hasJoint(j))
    {
      mc_rtc::log::error_and_throw("HandoverRobogamiController: the human has no joint {} to free", j);
    }
    auto i = human.jointIndexByName(j);
    human.vl()[i] = humanVl_[i];
    human.vu()[i] = humanVu_[i];
  }
  // The kinematics constraint copies the bounds when created: replace it
  auto old = humanConstraint_;
  if(old) { solver().removeConstraintSet(*old); }
  humanConstraint_ = std::make_shared<mc_solver::KinematicsConstraint>(
      robots(), robots().robotIndex(human.name()), solver().dt(), std::array<double, 3>{0.1, 0.01, 0.5}, 1.0);
  solver().addConstraintSet(*humanConstraint_);
  std::replace(constraints_.begin(), constraints_.end(), std::static_pointer_cast<mc_solver::ConstraintSet>(old),
               std::static_pointer_cast<mc_solver::ConstraintSet>(humanConstraint_));
  mc_rtc::log::info("HandoverRobogamiController: human joints free to move: {}", mc_rtc::io::to_string(joints));
}

void HandoverRobogamiController::showWorkspaceShape()
{
  auto cfg = config()("workspaceShape", mc_rtc::Configuration{});
  if(!gui() || !cfg("show", false)) { return; }
  std::string file = cfg("file", std::string{});
  if(file.empty())
  {
    // Next to the workspaces (mc_robogami installs workspace_shapes.json with them)
    std::string dir = config()("workspace", mc_rtc::Configuration{})("directory", std::string{});
    file = (dir.empty() ? mc_robogami::Workspace::directory() : dir) + "/workspace_shapes.json";
  }
  std::string kind = cfg("kind", std::string{"superellipsoid_3lobed"});
  auto skip = [&](const std::string & why)
  { mc_rtc::log::warning("HandoverRobogamiController: workspace shape not shown: {}", why); };
  if(file.empty() || !std::filesystem::exists(file)) { return skip(fmt::format("no file {}", file)); }
  mc_rtc::Configuration shapes(file);
  const auto & arm = workspace_->arm();
  if(!shapes.has(arm)) { return skip(fmt::format("{} has no fits for {} (fit_shapes.py --arms {})", file, arm, arm)); }
  auto armShapes = shapes(arm);
  // A fit of this workspace case if there is one, else the geometric one (the same for arms of up to 3 modules)
  std::string caseName = armShapes.has(workspaceCase_) ? workspaceCase_ : "geometric";
  if(!armShapes.has(caseName)) { return skip(fmt::format("no {} or geometric fit of {}", workspaceCase_, arm)); }
  if(caseName != workspaceCase_ && workspace_->caseByName(workspaceCase_).volume != workspace_->geometric().volume)
  {
    mc_rtc::log::warning("HandoverRobogamiController: the workspace shape is the geometric workspace's fit, which "
                         "differs from case {} (fit_shapes.py --arms {} --case {})",
                         workspaceCase_, arm, workspaceCase_);
  }
  auto fits = armShapes(caseName)("shapes");
  if(!fits.has(kind)) { return skip(fmt::format("no {} fit of {} {}", kind, arm, caseName)); }
  auto fit = fits(kind);
  auto p = fit("params");

  // Every shape as a two-part superellipsoid of revolution about the base z axis, radius a (1 + e cos 3 phi):
  // |r/a|^p + |(z - z0)/c|^q = 1, c and q above (top) and below (bottom) z0 (fit_shapes.py)
  std::string base = kind.substr(0, kind.find("_3lobed"));
  double z0 = p("z0"), a = p("a"), e = p("e", 0.0);
  double cTop, cBottom, pr = 2.0, qTop = 2.0, qBottom = 2.0;
  if(base == "superellipsoid")
  {
    cTop = p("c_top");
    cBottom = p("c_bottom");
    pr = p("p");
    qTop = p("q_top");
    qBottom = p("q_bottom");
  }
  else if(base == "ellipsoid") { cTop = cBottom = p("c"); }
  else if(base == "half_ellipsoid")
  {
    cTop = p("c");
    cBottom = 0.0;
  }
  else { return skip(fmt::format("unknown shape kind {}", kind)); }
  const int nPhi = cfg("azimuthSteps", 96), nU = cfg("heightSteps", 32);
  auto vertices = std::make_shared<std::vector<Eigen::Vector3d>>();
  auto triangles = std::make_shared<std::vector<std::array<size_t, 3>>>();
  // Rings from the bottom pole (u = -1) to the top pole (u = 1), u = sin(theta) for denser rings at the poles
  vertices->emplace_back(0.0, 0.0, z0 - cBottom);
  for(int k = 1; k < nU; ++k)
  {
    double u = std::sin(-mc_rtc::constants::PI / 2.0 + mc_rtc::constants::PI * k / nU);
    double c = u >= 0 ? cTop : cBottom, q = u >= 0 ? qTop : qBottom;
    double rho = std::pow(std::max(0.0, 1.0 - std::pow(std::abs(u), q)), 1.0 / pr);
    for(int j = 0; j < nPhi; ++j)
    {
      double phi = 2.0 * mc_rtc::constants::PI * j / nPhi;
      double r = a * (1.0 + e * std::cos(3.0 * phi)) * rho;
      vertices->emplace_back(r * std::cos(phi), r * std::sin(phi), z0 + c * u);
    }
  }
  vertices->emplace_back(0.0, 0.0, z0 + cTop);
  const size_t top = vertices->size() - 1;
  auto ring = [nPhi](int k, int j) { return static_cast<size_t>(1 + (k - 1) * nPhi + (j % nPhi)); };
  for(int j = 0; j < nPhi; ++j)
  {
    triangles->push_back({0, ring(1, j + 1), ring(1, j)});
    triangles->push_back({top, ring(nU - 1, j), ring(nU - 1, j + 1)});
    for(int k = 1; k + 1 < nU; ++k)
    {
      triangles->push_back({ring(k, j), ring(k, j + 1), ring(k + 1, j + 1)});
      triangles->push_back({ring(k, j), ring(k + 1, j + 1), ring(k + 1, j)});
    }
  }

  std::array<double, 4> color = cfg("color", std::array<double, 4>{1.0, 0.45, 0.1, 0.3});
  mc_rtc::gui::PolyhedronConfig style;
  style.triangle_color = mc_rtc::gui::Color(color[0], color[1], color[2], color[3]);
  style.use_triangle_color = true;
  style.show_edges = false;
  style.show_vertices = false;
  const std::string name = "Workspace shape";
  gui()->removeElement({"Handover"}, name);
  gui()->addElement({"Handover"}, mc_rtc::gui::Polyhedron(
                                      name, style,
                                      [this, vertices]()
                                      {
                                        const auto X_0_base = robots().robot(modules_.front()).bodyPosW("base");
                                        std::vector<Eigen::Vector3d> world;
                                        world.reserve(vertices->size());
                                        for(const auto & v : *vertices)
                                        {
                                          world.push_back((sva::PTransformd(v) * X_0_base).translation());
                                        }
                                        return world;
                                      },
                                      [triangles]() { return *triangles; }));
  mc_rtc::log::info("HandoverRobogamiController: workspace shape {} of {} {} in the GUI (IoU {:.2f} with the workspace)",
                    kind, arm, caseName, static_cast<double>(fit("iou")));
}

double HandoverRobogamiController::maxTorqueStallRatio() const
{
  double r = 0.0;
  for(size_t k = 0; k < motorTorques_.size(); ++k)
  {
    const auto & m = motorTorques_[k];
    double tau = torqueMode_ == TorqueMode::Monitor && staticTau_.size() == static_cast<Eigen::Index>(motorTorques_.size())
                     ? staticTau_[static_cast<Eigen::Index>(k)]
                     : robots().robot(m.module).mbc().jointTorque[m.jointIndex][0];
    r = std::max(r, std::abs(tau) / m.stall);
  }
  return r;
}

void HandoverRobogamiController::makeSurfaceRigid(mc_rbdyn::Robot & robot, const std::string & surface, double radius)
{
  // The descriptions' single-point planar surfaces can only push. A gripper surface (bilateral contact) with three
  // points around the origin, each with two opposite friction cones, transmits a full wrench.
  if(!robot.hasSurface(surface))
  {
    mc_rtc::log::warning("HandoverRobogamiController: no surface {} on {} to make rigid", surface, robot.name());
    return;
  }
  const auto & old = robot.surface(surface);
  std::vector<sva::PTransformd> points;
  for(double a : {mc_rtc::constants::PI / 2.0, mc_rtc::constants::PI * 7.0 / 6.0, mc_rtc::constants::PI * 11.0 / 6.0})
  {
    Eigen::Vector3d p(radius * std::cos(a), radius * std::sin(a), 0.0);
    points.emplace_back(Eigen::Matrix3d::Identity(), p);
    points.emplace_back(sva::RotX(mc_rtc::constants::PI), p);
  }
  robot.addSurface(std::make_shared<mc_rbdyn::GripperSurface>(surface, old.bodyName(), old.X_b_s(), old.materialName(),
                                                              points, sva::PTransformd::Identity(), 0.0),
                   false);
}

std::shared_ptr<mc_solver::DynamicsConstraint> HandoverRobogamiController::moduleDynamics(
    const std::string & module,
    const mc_rtc::Configuration & config)
{
  auto & robot = robots().robot(module);
  double fraction = config("stallTorqueFraction", 0.3);
  double passiveTorque = config("passiveTorqueLimit", 0.0);
  auto & tl = robot.tl();
  auto & tu = robot.tu();
  std::vector<bool> isMotor(robot.mb().nrJoints(), false);
  size_t first = motorTorques_.size();
  registerMotors(module, config);
  for(size_t k = first; k < motorTorques_.size(); ++k)
  {
    const auto & m = motorTorques_[k];
    isMotor[m.jointIndex] = true;
    tl[m.jointIndex][0] = -fraction * m.stall;
    tu[m.jointIndex][0] = fraction * m.stall;
  }
  for(int i = 1; i < robot.mb().nrJoints(); ++i)
  {
    if(isMotor[i] || robot.mb().joint(i).dof() == 0) { continue; }
    for(size_t k = 0; k < tl[i].size(); ++k)
    {
      tl[i][k] = -passiveTorque;
      tu[i][k] = passiveTorque;
    }
  }
  auto damper = config("damper", std::array<double, 3>{0.1, 0.01, 0.5});
  double velocityPercent = config("velocityPercent", 0.5);
  mc_rtc::log::info("HandoverRobogamiController: {} motor torques limited to {:.0f}% of stall", module,
                    fraction * 100.0);
  return std::make_shared<mc_solver::DynamicsConstraint>(robots(), robot.robotIndex(), solver().dt(), damper,
                                                         velocityPercent);
}
