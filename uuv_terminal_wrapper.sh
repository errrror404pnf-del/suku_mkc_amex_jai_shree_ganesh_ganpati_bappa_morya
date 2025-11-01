#!/bin/bash

echo $$ >> /tmp/uuv_terminals.pids

cd ~/Desktop/test

source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.sh

source ~/Desktop/test/install/setup.bash

eval "$@"

exec bash

