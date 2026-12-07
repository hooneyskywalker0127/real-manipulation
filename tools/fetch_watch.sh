#!/bin/bash
# Step and failure lines of a running fetch (tools/fetch_plan.sh output file), one per line as they come: the watch that
# worked on 12/04. Every stage after tail must flush per line (grep --line-buffered); a `cut` here on 12/07 held every
# line back and no step was reported during two runs.
tail -n +1 -F "${1:?output file of the run}" 2>/dev/null | grep -a --line-buffered -E "^\[[0-9:]+\] +(\[|seen|not seen|close|correction|pipeline|execute|nothing|STOP|no usable|lidar match too|did not)|^STOP|^ARRIVED|FAILED|JUMPED|^ALIGN|too large|^FOUND|^NOT|^Height filter|^plan_grasp succeeded|WARNING - All plan_grasp|^  segment carry|carry plan failed|no lift segment|^\[check\]|^\[aiw_ros_execute\]|^\[aiw_present\]|lidar match|goal rejected|no path|no reachable|^STAND|expected at|--near|Vertical filter|Arm-side filter|Square filter|check refused|no trajectory on|JOINT NEAR|pick_and_carry: carry|STOP: no plan|\] 5\. GraspGenX|Traceback|syntax error|EXIT "
