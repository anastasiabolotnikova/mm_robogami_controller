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

## States

The FSM transitions are `Strict`: each state runs until you manually confirm the next transition in the GUI.

- **MMRobogamiController_Initial**: entry state, transitions immediately to `DefaultPosture`.
- **DefaultPosture**: sets all three modules' active joints (`l1`/`l2`/`l3`) to a default folded posture (0.17 rad, ~10°).
- **StretchOut**: sets all three modules' active joints to a stretched-out posture (1.0 rad, ~57°).
- **AvoidBoxCollision**: a box is placed above `robogami_3`'s top plate (see `reset()` in `MMRobogamiController.cpp`), and a minimum distance constraint (`iDist: 0.07`, `sDist: 0.01`) between the plate and the box is added for the duration of this state. You can interactively drag `robogami_3`'s end-effector (the `topCenter` frame, position only) via the GUI and see the constraint keep it from colliding with the box.
- **EndEffectorControl**: same interactive end-effector dragging as `AvoidBoxCollision`, without the box or its distance constraint.

Transition chain: `MMRobogamiController_Initial` → `DefaultPosture` → `StretchOut` → `AvoidBoxCollision` → `EndEffectorControl`. `EndEffectorControl` has a configured transition back to `DefaultPosture`, but it never fires in practice: the state never signals completion, so once you reach it, it runs indefinitely.

