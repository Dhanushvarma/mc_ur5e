# UR5e | UR7e robot module for [mc_rtc](https://jrl-umi3218.github.io/mc_rtc/)

> **CALL-M line.** This fork's default branch `callm` is the version CALL-M (a UR5e on a TriOrb base, run by
> the mc_rtc controller CallmWbc) uses; `main` mirrors isri-aist's `main`. The commits each NUC image was built from
> are tagged `callm-nuc-<date>`. On top of isri-aist, `callm` adds tool variants with mc_robot_tools, among them the CALL-M
> arm `UR5eCallM` and `UR5eCallMFloatingBase` (the wrist mount and the 2F-85).

This package contains a software representation, or a robot module, of [UR5e | UR7e](https://www.universal-robots.com/products/ur5-robot/) robot platform. This robot module is used by [mc_rtc](https://jrl-umi3218.github.io/mc_rtc/) framework to realize control of UR5e robot in simulation or in experiments with real platform.

> **UR5e and UR7e share the same mechanical design.**

## Required dependencies
- [mc_rtc](https://jrl-umi3218.github.io/mc_rtc/)
- [mc_ur5e_description](https://github.com/isri-aist/mc_ur5e_description)

## Tool variants

With [mc_robot_tools](https://github.com/isri-aist/mc_robot_tools) installed, the module also provides the UR5e
with tools on its flange (`tool0`), as [mc_kinova](https://github.com/isri-aist/mc_kinova) does for the Kinova Gen3.
CMake finds mc_robot_tools by itself; only the tools it was built with are available.

| Robot | Tools |
|---|---|
| `UR5eGripper` | the first gripper found (Robotiq 2F-85) |
| `UR5eCamera` | RealSense D435 |
| `UR5eCameraGripper` | RealSense D435, and the gripper on it |
| `UR5e<tools>` | explicit, e.g. `UR5eRobotiq2f85Gripper`, `UR5eRealSenseD435Robotiq2f85Gripper` |
| `UR5eCallM` | the CALL-M arm: its wrist mount `CallMEefMount` with the Robotiq 2F-85, as its MuJoCo model has them. The robot is named `ur5e`, like the plain UR5e |

Every variant also exists with the `FloatingBase` suffix. The tools are checked against the base, shoulder, upper arm
and forearm for self-collisions. The mimic joints of a gripper's linkage are not in the reference joint order: a
driver reports and commands the actuated joint only, and the mimics follow it.

## Build instructions

```
$ git clone https://github.com/isri-aist/mc_ur5e
$ cd mc_ur5e
$ mkdir build
$ cd build
$ cmake ..
$ make
$ sudo make install
```
