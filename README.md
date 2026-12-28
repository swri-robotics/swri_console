# swri_console

![screenshot](doc/images/screenshot.png)

swri_console is an alternative to rqt_console for viewing the ROS console output.  swri_console was written to scale well to large systems with heavy console output.  It stays responsive under fire and allows users to quickly find information to track down problems.

## Features

- High performance; swri_console handles receiving thousands of logs per second and storing millions in memory while staying responsive
- Ctrl or shift-click to quickly select which nodes you want to monitor
- Hide or show log messages based on substring matches, or, if you need more power, regular expressions
- Hide, show, and colorize log messages based on severity
- Light and dark themes, which follow the desktop by default (Options > Theme)
- Save and load log messages to text files
- Load log messages directly from the `/rosout` topic in a bag file
- Right-click on nodes to dynamically set their logger levels
   - *Requires ROS 2 Iron or newer*

## Supported ROS Distributions
The package currently supports all ROS 2 distributions up to `rolling`. Branches marked `*-eol` indicate a distribution that is at end of life status and is no longer updated.

Build Status
------------

### Branches

&nbsp; | **Humble** | **Jazzy** | **Lyrical** | **Rolling**
:--- | :---: | :---: | :---: | :---:
Branch | [`humble`](https://github.com/swri-robotics/swri_console/tree/ros2-devel) | [`jazzy`](https://github.com/swri-robotics/swri_console/tree/ros2-devel) | [`lyrical`](https://github.com/swri-robotics/swri_console/tree/ros2-devel) | [`rolling`](https://github.com/swri-robotics/swri_console/tree/ros2-devel)

### Released Versions

&nbsp; | **Humble** | **Jazzy** | **Lyrical** | **Rolling**
:--- | :---: | :---: | :---: | :---:
Version | [![ROS2 Humble](https://img.shields.io/ros/v/humble/swri_console.svg?style=flat-square)](https://index.ros.org/r/swri_console/#humble) | [![ROS2 Jazzy](https://img.shields.io/ros/v/jazzy/swri_console.svg?style=flat-square)](https://index.ros.org/r/swri_console/#jazzy) | [![ROS2 Lyrical](https://img.shields.io/ros/v/lyrical/swri_console.svg?style=flat-square)](https://index.ros.org/r/swri_console/#lyrical) | [![ROS2 Rolling](https://img.shields.io/ros/v/rolling/swri_console.svg?style=flat-square)](https://index.ros.org/r/swri_console/#rolling)

### CI

&nbsp; | **Humble** | **Jazzy** | **Lyrical** | **Rolling**
:--- | :---: | :---: | :---: | :---:
`testing` | [![humble testing](https://github.com/swri-robotics/swri_console/actions/workflows/humble_testing.yml/badge.svg?branch=ros2-devel)](https://github.com/swri-robotics/swri_console/blob/ros2-devel/.github/workflows/humble_testing.yml) | [![jazzy testing](https://github.com/swri-robotics/swri_console/actions/workflows/jazzy_testing.yml/badge.svg?branch=ros2-devel)](https://github.com/swri-robotics/swri_console/blob/ros2-devel/.github/workflows/jazzy_testing.yml) | [![lyrical testing](https://github.com/swri-robotics/swri_console/actions/workflows/lyrical_testing.yml/badge.svg?branch=ros2-devel)](https://github.com/swri-robotics/swri_console/blob/ros2-devel/.github/workflows/lyrical_testing.yml) | [![rolling testing](https://github.com/swri-robotics/swri_console/actions/workflows/rolling_testing.yml/badge.svg?branch=ros2-devel)](https://github.com/swri-robotics/swri_console/blob/ros2-devel/.github/workflows/rolling_testing.yml)
`main` | [![humble main](https://github.com/swri-robotics/swri_console/actions/workflows/humble_main.yml/badge.svg?branch=ros2-devel)](https://github.com/swri-robotics/swri_console/blob/ros2-devel/.github/workflows/humble_main.yml) | [![jazzy main](https://github.com/swri-robotics/swri_console/actions/workflows/jazzy_main.yml/badge.svg?branch=ros2-devel)](https://github.com/swri-robotics/swri_console/blob/ros2-devel/.github/workflows/jazzy_main.yml) | [![lyrical main](https://github.com/swri-robotics/swri_console/actions/workflows/lyrical_main.yml/badge.svg?branch=ros2-devel)](https://github.com/swri-robotics/swri_console/blob/ros2-devel/.github/workflows/lyrical_main.yml) | not built

### amd64 dev

&nbsp; | **Humble** | **Jazzy** | **Lyrical** | **Rolling**
:--- | :---: | :---: | :---: | :---:
[`swri_console`](https://github.com/swri-robotics/swri_console) | [![dev](https://build.ros2.org/buildStatus/icon?job=Hdev__swri_console__ubuntu_jammy_amd64)](https://build.ros2.org/job/Hdev__swri_console__ubuntu_jammy_amd64/) | [![dev](https://build.ros2.org/buildStatus/icon?job=Jdev__swri_console__ubuntu_noble_amd64)](https://build.ros2.org/job/Jdev__swri_console__ubuntu_noble_amd64/) | [![dev](https://build.ros2.org/buildStatus/icon?job=Ldev__swri_console__ubuntu_resolute_amd64)](https://build.ros2.org/job/Ldev__swri_console__ubuntu_resolute_amd64/) | [![dev](https://build.ros2.org/buildStatus/icon?job=Rdev__swri_console__ubuntu_resolute_amd64)](https://build.ros2.org/job/Rdev__swri_console__ubuntu_resolute_amd64/)

### amd64 bin

Package | **Humble** | **Jazzy** | **Lyrical** | **Rolling**
:--- | :---: | :---: | :---: | :---:
[`swri_console`](https://index.ros.org/p/swri_console/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Hbin_uJ64__swri_console__ubuntu_jammy_amd64__binary)](https://build.ros2.org/job/Hbin_uJ64__swri_console__ubuntu_jammy_amd64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Jbin_uN64__swri_console__ubuntu_noble_amd64__binary)](https://build.ros2.org/job/Jbin_uN64__swri_console__ubuntu_noble_amd64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Lbin_uR64__swri_console__ubuntu_resolute_amd64__binary)](https://build.ros2.org/job/Lbin_uR64__swri_console__ubuntu_resolute_amd64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Rbin_uR64__swri_console__ubuntu_resolute_amd64__binary)](https://build.ros2.org/job/Rbin_uR64__swri_console__ubuntu_resolute_amd64__binary/)

### arm64 bin

Package | **Humble** | **Jazzy** | **Lyrical** | **Rolling**
:--- | :---: | :---: | :---: | :---:
[`swri_console`](https://index.ros.org/p/swri_console/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Hbin_ujv8_uJv8__swri_console__ubuntu_jammy_arm64__binary)](https://build.ros2.org/job/Hbin_ujv8_uJv8__swri_console__ubuntu_jammy_arm64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Jbin_unv8_uNv8__swri_console__ubuntu_noble_arm64__binary)](https://build.ros2.org/job/Jbin_unv8_uNv8__swri_console__ubuntu_noble_arm64__binary/) | not built | not built
