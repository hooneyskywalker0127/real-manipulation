# The two LakiBeam scans as the one /scan the real robot gives Nav2: ai_worker's dual_laser_merger_node with the parameters of
# ffw_bringup/launch/ffw_mobile_base_ai.launch.py (target_frame base_link, -pi..pi, increment 0.006545 rad, range 0.05..20 m,
# use_inf). Each lidar is its azimuths (rad, in the sensor's own frame) and ranges (m); its mount is (x, y, yaw) in base_link.
# Pure numpy so tools/aiw_sim_ros.py can use it and it can be checked without ROS or Isaac:  python3 tools/aiw_scan_merge.py
import math

import numpy as np

ANGLE_MIN, INCREMENT, RANGE_MIN, RANGE_MAX = -math.pi, 0.006544985, 0.05, 20.0
N_BINS = int(round(2 * math.pi / INCREMENT))          # 960


def merge_scans(lidars):
    """lidars: [((mx, my, myaw), azimuth[N], range[N]), ...] -> ranges[N_BINS] in base_link, inf where nothing was hit."""
    out = np.full(N_BINS, np.inf, np.float32)
    for (mx, my, myaw), az, rng in lidars:
        az, rng = np.asarray(az, np.float64), np.asarray(rng, np.float64)
        ok = np.isfinite(rng) & (rng >= RANGE_MIN) & (rng <= RANGE_MAX)
        a = myaw + az[ok]
        x, y = mx + rng[ok] * np.cos(a), my + rng[ok] * np.sin(a)     # the hit points in base_link
        r, th = np.hypot(x, y), np.arctan2(y, x)                       # and as seen from base_link's origin
        i = np.clip(((th - ANGLE_MIN) / INCREMENT).astype(int), 0, N_BINS - 1)
        np.minimum.at(out, i, r.astype(np.float32))
    return out


def self_test():
    # left lidar at (-0.1119, 0.24) turned +90 deg (the URDF mount), a wall point 2 m in its own +x = base_link +y direction
    ranges = merge_scans([((-0.111881, 0.240, math.pi / 2), [0.0], [2.0])])
    i = int(np.argmax(np.isfinite(ranges)))
    th = ANGLE_MIN + (i + 0.5) * INCREMENT
    assert np.isfinite(ranges).sum() == 1
    assert abs(th - math.atan2(2.24, -0.111881)) < INCREMENT and abs(ranges[i] - math.hypot(2.24, 0.111881)) < 1e-4
    # both lidars see the same point straight behind the robot: the nearer reading wins, nothing is doubled
    behind = merge_scans([((0.0, 0.2, 0.0), [math.pi], [3.0]), ((0.0, -0.2, 0.0), [math.pi], [2.0])])
    assert np.isfinite(behind).sum() == 2 and np.nanmin(behind) < 3.0
    # inf, below range_min and above range_max are dropped
    assert not np.isfinite(merge_scans([((0, 0, 0), [0.0, 0.1, 0.2], [np.inf, 0.01, 25.0])])).any()
    print("[aiw_scan_merge] self-test OK")


if __name__ == "__main__":
    self_test()
