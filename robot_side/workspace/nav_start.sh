#!/bin/bash
# Nav2 on the saved map without the footprint collision monitor (its radius-0.4 circle contains the robot's own body points)
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
exec ros2 launch ffw_navigation navigation.launch.py \
  map:=/workspace/maps/map_261125_143529.yaml \
  params_file:=/workspace/maps/navigation_no_footprint_monitor.yaml
