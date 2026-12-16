# handover_robogami_controller

A B-M-S robogami arm (big, medium and small module, stacked unturned) worn on the outer side of a standing human's left
shin. It picks a small ball up from the ground and brings it as close as possible to the human's left hand. Then the
human leans left and forward, takes the ball in that hand and straightens up.

## Setup

- **Human:** `male` from `person_description`, fixed at the hips (waist joints `Torso_0` lateral, negative
  to the left, `Torso_1` forward, `Torso_2` twist), standing with its soles on the ground (z = 0) and its arms hanging.
  Its joint velocity bounds are zero until `TouchBall`, so the human doesn't move before that state, except its neck.
- **Gaze:** the human looks at the ball throughout (`gaze`): a vector orientation task points the head's forward axis
  from its eyes (`HumanEyes` frame) at the ball, moving only the neck (`Head_1` nod, `Head_2` turn).
- **Mount:** the arm sits on the shin surface `LeftShinSide`, shifted along the shin so that the lowest point of the
  arm's workspace is `groundClearance` (5 cm) above the ground. The shift is computed at start and logged. With B-M-S
  it is −5.1 cm (−3.8 cm with `B-M-S-yaw60`, the medium module turned 60° on the big one). `mountOffset` (default
  0) moves the mount out along the surface's normal, e.g. so that the base plate stays out of the leg mesh.
- **Workspace:** mc_robogami's precomputed workspace of the arm (`<mc_robogami/workspace.h>`), named by
  `workspace.arm` (default `B-M-S`; `B-M-S-yaw60` for the turned arm, 11 % more workspace; empty: the arm of
  `modules`). It uses the case for the arm base's gravity direction on this mount (`x_up`: base x axis up). Its lowest
  point sets the mount and the ball's position. The modules are stacked with the workspace's yaw unless
  `connectionYawDeg` (deg per connection) overrides it. The controller warns if the workspace was made for another
  torque limit than `dynamics`.
- **Start posture:** `initialPosture` (default `compact`) puts every module in mc_robogami's named posture
  (`<mc_robogami/robogami_postures.h>`: compact, mid-compact, middle, mid-stretched, stretched) before the arm is
  mounted; empty keeps the robot modules' default stance. From the default stance a 4-module arm (B-M-M-S) starts at 37 % of stall on the first
  module's motor l1, above the 30 % limit; from compact it starts at 20 %.
- **Ball:** `description/` (7 cm diameter, 30 g). It lies on the ground directly under the workspace's lowest point,
  so its top is 2 cm inside the workspace.
- **Motor torques** (`dynamics`, 30% of stall): `mode: monitor` (default) computes every motor's static torque from
  the current pose each step (each module's gravity balanced by its motors and the contact wrenches), logs it
  (`torqueStallRatio_*`, `maxTorqueStallRatio`), shows it in the GUI and warns when a motor goes above the limit, but
  doesn't limit it. `mode: constraint` limits the motor torques in the QP instead, as the other robogami controllers:
  the contact forces become QP variables and a step takes about 35 ms instead of 2.5 (0.15x real time instead of 2x).
  Both give the same torques with the arm at rest; in motion the QP's include the dynamic torques (here up to 3
  points of % more). In this task the peak is 16% of stall.
- **Collisions:** every module avoids the human's left leg (thigh, shin, foot) and left hand, except module 1 against
  the shin it is mounted on.

## States

`RobogamiReach` moves the end-effector, or the carried ball, to a target and waits until it settles or times out.
It can also aim the end-effector's axis (`axis`, `axisWeight`). That is off here: near the bottom of the workspace
the end-effector can't point straight down, and asking for it held the arm 12 mm above the ball. The FSM chains four
instances:

| State | Moves | Target |
|---|---|---|
| `AboveBall` | end-effector | 8 cm above the ball's center |
| `PickUp` | end-effector | top of the ball; then grasps it (output `Missed` if more than 1 cm away) |
| `Lift` | ball | 15 cm above where it lay |
| `Handover` | ball | center of the left palm, as close as the arm gets (a collision constraint would stop it 5 mm from the hand); holds there |

`TouchBall` (`HumanReach`) then frees the human's waist and left arm and drives the palm center to the ball while the
arm holds the ball still. The ball-hand collision constraint (`touchDistance`, 2 mm) stops the hand on the ball.
`jointRanges` lets the waist bend only left and forward, and `postureTarget`/`postureJointWeights` ask for a lean of
−0.6 rad lateral and 0.9 rad forward. Self-collision pairs keep the hand and forearm off the left thigh and the hips.
It ends once the hand stays within `touchTolerance` (0.5 mm) of the touch distance, after about 4.3 s, with the
hand 2 mm from the ball and the waist at −33° lateral and 48° forward (without `touchTolerance` it waits until the
waist stops creeping, about 7 s). The palm center stays 96 mm from the ball (the fingers touch first). Then it holds
the pose. `TouchBall_handBallDistance` logs
the hand-ball hull distance, `TouchBall_touchGap` the palm-center gap.

`TakeBall` (`HumanTakeBall`) gives the ball to the human: from then on it moves with `LHandLink`, and the arm lets go
(the ball-hand collision limits go). `StandUp` (`HumanPosture`) then stops the gaze and brings the waist and the neck
back to straight (`posture`: all `Torso_*` and `Head_*` at 0) while the left arm keeps its pose. It settles after
about 4 s, within 2° of the targets.

The GUI (`Handover` category) shows the arm's workspace (`workspace` block), its lowest point and each state's
target. It also shows a fitted shape of that workspace (`workspaceShape`, by default the three-lobed superellipsoid,
IoU 0.86 for B-M-S, 0.93 for B-M-S-yaw60). The shape comes from `workspace_shapes.json`, installed by mc_robogami with
its workspaces (written by its `workspace/scripts/fit_shapes.py`; `workspaceShape.file` to use another one).

The robogami has no gripper, so grasping attaches the ball to the end-effector where it is, as the cup in
`pbvs_robogami_controller`. The ball then becomes a frame (`ball`) and a collision sphere on the last module.

## Running

The global `mc_rtc.yaml` needs:

```yaml
MainRobot: person_male_fixed
Enabled: HandoverRobogamiController
```

It needs mc_person (`find_package(mc_person)`, the `person_*` robot modules), mc_robogami (`find_package(mc_robogami)`, with its workspaces and the
shapes fitted to them): the robogami superbuild builds them all. Don't rename the main robot
(`MainRobot: name: ...` in the controller config): mc_rtc then fails at start ("No robot named male").

`scripts/run_headless.sh OUT_DIR` runs the whole FSM headless from the build tree, without installing the controller
or editing `mc_rtc.yaml`, and stops at the first QP failure (`grep "settled\|Completed" OUT_DIR/out.log`; options in
the script's header).

## Limitations

- **Hand out of reach:** the left palm (0.79 m up) is above the arm's reach: the workspace's top is 0.49 m above
  the ground, 31 cm from the palm. `Handover` brings the ball to the top of the workspace, 29 cm below the palm, so
  the human has to lean to touch it.
- **Human reach:** kinematic only (no balance, no human joint torques). There are no torso-thigh collision pairs
  (they made the QP fail). Forward leans past about 1.5 rad gave QP failures.
- **Gaze:** the neck's nod (`Head_1`, 0.85 rad down: a typical neck's) is reached in about 2 s: the head points
  about 44° off the ball on the ground and 45-48° off in `TouchBall` (`gazeError` in the log; a person would look
  further down with the eyes).
- **Torques in monitor mode:** static only, and not enforced: a target the workspace puts within the torque limit
  is reachable, but nothing stops the arm from going above the limit on the way.
- **Ball weight:** the ball's weight is not in the motor torques.
- **Ground:** no collision with the ground. The end-effector can't go below 5 cm, but other module parts are not
  checked.
- **Kinematic grasp:** the ball is attached kinematically; there is no grasp force.
