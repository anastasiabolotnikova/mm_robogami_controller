Multi-module Robogami arm mc_rtc FSM controller
================

This controller is used to create robotic arms composed of several Robogami modules serially attached to one another.

## Clone

```
git clone https://github.com/anastasiabolotnikova/multi_module_robogami_controller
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
Modify the mc_rtc configuration file `$INSTALL_PREFIX/etc/mc_rtc.yaml` so that is uses the Robogami robot and newly installed MultiModuleRobogamiController:
```
MainRobot: env/groud
Enabled: MultiModuleRobogamiController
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

