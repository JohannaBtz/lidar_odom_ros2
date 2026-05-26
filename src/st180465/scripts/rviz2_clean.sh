#!/bin/bash
unset GTK_PATH
export LD_LIBRARY_PATH=$(echo "$LD_LIBRARY_PATH" | tr ':' '\n' | grep -v '/snap/' | tr '\n' ':')
exec /opt/ros/jazzy/lib/rviz2/rviz2 "$@"