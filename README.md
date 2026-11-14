MMRobogamiController (Multi-Module Robogami arm mc_rtc FSM controller)
================

This controller is used to create robotic arms composed of several Robogami modules serially attached to one another. "MM" stands for "Multi-Module".

## Clone

```
git clone https://github.com/anastasiabolotnikova/mm_robogami_controller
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
Modify the mc_rtc configuration file `$INSTALL_PREFIX/etc/mc_rtc.yaml` so that it uses the box as the main robot and enables the newly installed MMRobogamiController:
```
# What robot is being controlled
MainRobot:
  module: object/box
# Enabled controllers
Enabled: [MMRobogamiController]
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

## Torque limits (simulation only)

`dynamics: {enabled: true}` in the controller configuration replaces each module's kinematics constraint by a dynamics
constraint that also limits the motor torques, to `stallTorqueFraction` (default 0.5) of each module's URDF effort,
i.e. of the motor stall torque (big 1.9, medium 1.4, small 0.92 Nm). The passive joints are not actuated
(`passiveTorqueLimit`, default 0 Nm), so the load goes through the closed leg chains; this needs Tasks with the
self-contact fix (branch `selfContactForces`). The structural contact surfaces (`rigidSurfaces` of every module, and
the surface the arm is mounted on) are replaced at start by surfaces that transmit a full wrench. Logged:
`torque_<module>_<motor>` and `torqueStallRatio_<module>_<motor>`; GUI: `Robogami/Torque` shows the largest share of
stall. The torque split is not unique (the QP has no torque objective): the constraint guarantees that a split within
the limits exists, and the logged torques are one such split.

It is off by default because it is too slow for real time: a control cycle takes about 36 ms instead of 2.5 ms
(5 ms time step). In simulation the base module's motors stay below about 8% of stall during the waypoint and circle
states. The modules' joint limits are set up in `MMRobogamiController.cpp` from `modules` and
`moduleKinematicsDamper`; the ground contact lists the module first, so that its surface decides the contact's
force model.

## States

The FSM transitions are `Strict`: each state runs until you manually confirm the next transition in the GUI.

- **MMRobogamiController_Initial**: entry state, transitions immediately to `DefaultPosture`.
- **DefaultPosture**: sets all three modules' active joints (`l1`/`l2`/`l3`) to a default folded posture (0.17 rad, ~10°).
- **StretchOut**: sets all three modules' active joints to a stretched-out posture (1.0 rad, ~57°).
- **AvoidBoxCollision**: a box is placed above `robogami_3`'s top plate (see `reset()` in `MMRobogamiController.cpp`), and a minimum distance constraint (`iDist: 0.07`, `sDist: 0.01`) between the plate and the box is added for the duration of this state. You can interactively drag `robogami_3`'s end-effector (the `topCenter` frame, position only) via the GUI and see the constraint keep it from colliding with the box.
- **EndEffectorControl**: same interactive end-effector dragging as `AvoidBoxCollision`, without the box or its distance constraint.

Transition chain: `MMRobogamiController_Initial` → `DefaultPosture` → `StretchOut` → `AvoidBoxCollision` → `EndEffectorControl`. `EndEffectorControl` has a configured transition back to `DefaultPosture`, but it never fires in practice: the state never signals completion, so once you reach it, it runs indefinitely.

