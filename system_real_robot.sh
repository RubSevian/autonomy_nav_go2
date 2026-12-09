#!/bin/bash
## @file system_real_robot.sh
# @brief Run the reference real-robot navigation launch profile.

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )"

cd $SCRIPT_DIR
source ./install/setup.bash
ros2 launch vehicle_simulator system_real_robot.launch
