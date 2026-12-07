# Drive the AI Worker up to an object the head camera saw from afar, through Nav2, so tools/aiw_pick_place.sh can take over.
# The object comes from find_by_text.py's "FOUND <label> <n_px> <x> <y> <z>" line: its centre in base_link (the capture is
# written in base_link, tools/aiw_prepare_capture.py). The robot's pose in the map is Nav2's own (TF map -> base_link, AMCL).
# The goal stands STANDOFF m from the object on the side the robot is on, facing it: the straight way in, no knowledge of the
# desk. Plan from there with the usual pipeline (it captures and finds the object again, so Nav2's few cm of goal error
# and the rough far-away depth do not matter).
#
#   ROS 2 (Nav2 running, AMCL has the pose):  python3 tools/aiw_nav_goal.py X Y          (prints, sends nothing)
#                                              python3 tools/aiw_nav_goal.py X Y --send
#   a fixed place in the map (the work spot the pipeline was tuned at):  python3 tools/aiw_nav_goal.py --map-goal GX GY GYAW --send
#   no ROS:                                    python3 tools/aiw_nav_goal.py --self-test
import argparse
import math
import time

STANDOFF = 0.8      # m from the object; the pipeline's REACH is 1.0 m, the right arm reaches 0.72 m from a shoulder 0.25 m off the axis


def standoff_goal(obj_base, robot_map, standoff=STANDOFF):
    """obj_base (x, y) in base_link; robot_map (x, y, yaw) of base_link in the map -> goal (x, y, yaw) in the map."""
    bx, by = obj_base
    rx, ry, ryaw = robot_map
    ox = rx + bx * math.cos(ryaw) - by * math.sin(ryaw)
    oy = ry + bx * math.sin(ryaw) + by * math.cos(ryaw)
    d = math.hypot(rx - ox, ry - oy)
    ux, uy = ((rx - ox) / d, (ry - oy) / d) if d > 1e-6 else (-math.cos(ryaw), -math.sin(ryaw))
    gx, gy = ox + ux * standoff, oy + uy * standoff
    return gx, gy, math.atan2(oy - gy, ox - gx)


def self_test():
    close = lambda a, b: all(abs(x - y) < 1e-9 for x, y in zip(a, b))
    # robot at the map origin facing +x, object 3 m ahead: stop 0.8 m short of it, still facing +x
    assert close(standoff_goal((3.0, 0.0), (0.0, 0.0, 0.0)), (2.2, 0.0, 0.0))
    # robot turned to +y at (1, 1), object 2 m ahead of it = (1, 3): goal (1, 2.2), facing +y
    assert close(standoff_goal((2.0, 0.0), (1.0, 1.0, math.pi / 2)), (1.0, 2.2, math.pi / 2))
    # object 2 m to the robot's left (+y of base_link) at yaw 0: the goal is on the robot's side, facing the object
    g = standoff_goal((0.0, 2.0), (0.0, 0.0, 0.0))
    assert close(g, (0.0, 1.2, math.pi / 2))
    # closer than the standoff already: back off to the standoff
    assert close(standoff_goal((0.5, 0.0), (0.0, 0.0, 0.0)), (-0.3, 0.0, 0.0))
    print("[aiw_nav_goal] self-test OK")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("x", type=float, nargs="?"); ap.add_argument("y", type=float, nargs="?")
    ap.add_argument("--standoff", type=float, default=STANDOFF)
    ap.add_argument("--map-goal", type=float, nargs=3, metavar=("GX", "GY", "GYAW"), help="drive to this map pose instead")
    ap.add_argument("--send", action="store_true")
    ap.add_argument("--self-test", action="store_true")
    a = ap.parse_args()
    if a.self_test:
        return self_test()
    if (a.x is None or a.y is None) and not a.map_goal:
        ap.error("X Y (the object's centre in base_link) are required")

    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from tf2_ros import Buffer, TransformListener

    rclpy.init()
    node = Node("aiw_nav_goal")
    buf = Buffer(); TransformListener(buf, node)
    while True:
        rclpy.spin_once(node, timeout_sec=0.1)
        if buf.can_transform("map", "base_link", rclpy.time.Time()):
            break
    t = buf.lookup_transform("map", "base_link", rclpy.time.Time()).transform
    q = t.rotation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    gx, gy, gyaw = a.map_goal or standoff_goal((a.x, a.y), (t.translation.x, t.translation.y, yaw), a.standoff)
    print(f"[aiw_nav_goal] robot in map ({t.translation.x:.2f}, {t.translation.y:.2f}, {yaw:.2f} rad); goal ({gx:.2f}, {gy:.2f}, "
          f"{gyaw:.2f} rad)" + ("" if a.map_goal else f", {a.standoff} m from the object"))
    if not a.send:
        print("[aiw_nav_goal] dry run; add --send to drive"); return

    cl = ActionClient(node, NavigateToPose, "navigate_to_pose")
    cl.wait_for_server()
    goal = NavigateToPose.Goal()
    goal.pose = PoseStamped()
    goal.pose.header.frame_id = "map"
    goal.pose.pose.position.x, goal.pose.pose.position.y = gx, gy
    goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(gyaw / 2), math.cos(gyaw / 2)
    for attempt in range(3):                           # AMCL can be off by a few dm while the robot turns: settle, look, retry
        fut = cl.send_goal_async(goal); rclpy.spin_until_future_complete(node, fut)
        handle = fut.result()
        if not handle.accepted:
            raise SystemExit("[aiw_nav_goal] Nav2 rejected the goal (inside an obstacle or outside the map?)")
        res = handle.get_result_async(); rclpy.spin_until_future_complete(node, res)
        status = res.result().status                   # 4 = SUCCEEDED (action_msgs/GoalStatus)
        print(f"[aiw_nav_goal] navigate_to_pose finished, status {status}")
        end = time.time() + 3.0
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        t = buf.lookup_transform("map", "base_link", rclpy.time.Time()).transform
        err = math.hypot(t.translation.x - gx, t.translation.y - gy)
        yerr = abs((2 * math.atan2(t.rotation.z, t.rotation.w) - gyaw + math.pi) % (2 * math.pi) - math.pi)
        print(f"[aiw_nav_goal] settled {err:.3f} m and {yerr:.3f} rad from the goal")
        if status != 4 or (err < 0.03 and yerr < 0.04):
            break
    node.destroy_node(); rclpy.shutdown()
    if status != 4:
        raise SystemExit(3)


if __name__ == "__main__":
    main()
