Robogami module mc_rtc FSM controller
================

## Clone

```
git clone https://github.com/anastasiabolotnikova/robogami_controller
```

## Build
```
mkdir -p build
cd build
cmake ../ -DCMAKE_BUILD_TYPE=RelWithDebInfo
make
sudo make install
```

## Configure
Modify the mc_rtc configuration file `$INSTALL_PREFIX/etc/mc_rtc.yaml` so that is uses the big Robogami model
(`robogami_big`, from [mc_robogami](https://github.com/anastasiabolotnikova/mc_robogami)) and the newly installed
RobogamiController (it warns at start if another model is loaded; see `expectedModule`):
```
# What robot is being controlled
MainRobot:
  module: robogami_big
  name: robogami_1
# Enabled controllers
Enabled: [RobogamiController]
```

## Run

Terminal 1
```
ros2 launch mc_rtc_ticker display.launch
```

Terminal 2
```
mc_rtc_ticker
```

![robogami](doc/robogami.gif)

## Torque limits

A dynamics constraint (config `dynamics`) enforces joint position, velocity and torque limits, replacing the usual
kinematics constraint:

- Motor torques are limited to `stallTorqueFraction` (default 0.5) of the URDF effort, which is the motor stall
  torque: 0.95 Nm per motor for `robogami_big`. Servos overheat when held near stall, so use a continuous-duty
  fraction.
- Passive joints are not actuated (`passiveTorqueLimit`, default 0 Nm), so the load goes through the closed leg chains.
  This needs Tasks with the self-contact fix (branch `selfContactForces`); the released Tasks ignores one side of each
  leg closure in the dynamics.
- The description's contact surfaces are single points that can only push, which cannot hold a closed chain or a
  bolted base. At start the controller replaces the `rigidSurfaces` (`Base`, `Top`, `Leg2`, `Leg3`, `TopLeg2`,
  `TopLeg3`) by gripper surfaces: three points on a circle of `rigidSurfaceRadius` (10 mm) around the surface
  origin, each with two opposite friction cones, so
  each contact transmits a full wrench. This is done only in this controller: in the description it would make every
  controller's QP several times slower (about 15 ms instead of 2-3 ms per cycle for three modules).
- The torque split between motors, contacts and the passive allowance is not unique (the QP has no torque
  objective): the constraint guarantees that a split within the limits exists, and the logged torques
  (`torque_l1`..., `torqueStallRatio_l1`..., `torque_passiveMaxAbs`) and the GUI panel `Robogami/Torque` show one
  such split, not the torques the real motors would see.

A single unloaded module needs very little torque (about 1% of stall), so the limit only restricts motion with a
load or for low `stallTorqueFraction` values. Set `dynamics: {enabled: false}` to go back to a kinematics-only
controller (joint position and velocity limits, same `damper` and `velocityPercent`; planar contact surfaces).

## States

`RobogamiController_Initial` → `DefaultPosture` → `StretchOut` → `WorkspaceSweep` → back to `DefaultPosture`
(the first three transitions are triggered from the GUI).

- `DefaultPosture`, `StretchOut`: all three motors to 10° and 57°.
- `WorkspaceSweep` (workspace analysis): drives the motors (`l1`, `l2`, `l3`) through a `grid`×`grid`×`grid` set of
  targets spanning their joint range (serpentine order, so consecutive targets are neighbours). For each target it
  waits until the motors reach it and the module settles (or `timeout`), then records the configuration the
  controller actually reached -- with all of its constraints: closed leg chains, joint limits and the module's
  distance limits (leg self-collision and spherical joint range) -- and the end-effector pose in the base frame.
  Results:
  - `outputFile` (default `/tmp/robogami_workspace.csv`; an existing file is not overwritten, later sweeps get
    `_2`, `_3`, ...), one row per target: target and reached motor angles,
    `reached` (all motors within `tolerance`), the largest motor error, the time it took, and the end-effector
    position (m), roll/pitch/yaw (rad) and `tilt` (rad, angle of the module axis -- `tiltAxis` of the frame, x
    for `endEffector` -- from the base z axis) in the base frame. Note that `endEffector` itself is rotated
    relative to the base (its x axis points along the module), so roll/pitch/yaw are not zero at rest;
  - the log: `WorkspaceSweep_index`, `_target`, `_q`, `_error`, `_X_base_endEffector`.

  The grid stays `margin` (0.02 rad) inside the motor limits, since the kinematics constraint never lets a joint get
  closer than 0.01 rad to a limit. Targets the constraints don't allow are not reached: the row then holds the
  closest configuration the controller got to, which is itself a reachable configuration. With the default 5 points per motor (125 targets) a sweep takes about 2-4 minutes.

## Reference

`RobogamiController` is a basis for a Robogami module control presented in the following manuscript:

```
@article{mete2026reconfiguration,
  title={Reconfiguration of supernumerary robotic limbs for human augmentation},
  author={Mustafa Mete and Anastasia Bolotnikova and Alexander Schuessler and Jamie Paik},
  journal={arXiv preprint arXiv:2603.29808},
  year={2026}
}

```

