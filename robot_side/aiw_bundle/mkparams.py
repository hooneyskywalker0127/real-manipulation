src = "/root/ros2_ws/install/ffw_navigation/share/ffw_navigation/config/navigation.yaml"
dst = "/workspace/maps/navigation_no_footprint_monitor.yaml"
s = open(src).read()
i = s.index("FootprintApproach:")
j = s.index("enabled: True", i)
open(dst, "w").write(s[:j] + "enabled: False" + s[j + len("enabled: True"):])
