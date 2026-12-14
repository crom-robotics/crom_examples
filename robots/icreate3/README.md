# EasyNav on CROM in an iRobot Create 3

A workspace to deploy EasyNav on CROM with `crom deploy` to an iRobot Create 3 base with a
Raspberry Pi 4 and an RPLIDAR S2, made from `crom deploy init --robot icreate3`.

```
./setup.sh <CROM> <EasyNavigation> <easynav_plugins>    # once: src/ and pixi.lock
crom doctor                                             # can the robot take it?
crom deploy                                             # built here for arm64, sent, started
crom deploy status
```

- The base speaks ROS 2 over DDS: `crom_dds_bridge` passes its topics to CROM and
  `/cmd_vel` back (D-94 of CROM).
- The packages are built on this computer for the robot (`build_on: here`); the Pi only
  unpacks them.
- `icreate3_nav` has the parameters of the robot and its map; put your map in
  `icreate3_nav/maps` (it is not kept in git) and name it in the parameters.
- The driver of the lidar comes from its sources at a known commit, with
  `patches/sllidar_ros2.patch`.
- `CROM_SSH_OPTIONS="-i <key>"` if the robot needs a key of its own.
