import sys, io, struct, json, os
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from PIL import Image
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

bag, out = sys.argv[1], sys.argv[2]
os.makedirs(out, exist_ok=True)
T = {"/zed/zed_node/left/image_rect_color/compressed": "color",
     "/zed/zed_node/depth/depth_registered/compressedDepth": "depth",
     "/scan": "scan", "/odom": "odom", "/cmd_vel": "cmd"}
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
r.set_filter(rosbag2_py.StorageFilter(topics=list(T)))
msgs = {k: [] for k in T.values()}
t0 = None
while r.has_next():
    top, data, ts = r.read_next()
    if t0 is None: t0 = ts
    k = T[top]
    if k in ("color", "depth", "scan"):
        msgs[k].append((ts, data, top))          # keep raw bytes, decode only a few
    else:
        m = deserialize_message(data, get_message(types[top]))
        msgs[k].append((ts, m))
dur = (max(x[0] for v in msgs.values() for x in v) - t0) / 1e9
print("duration s", round(dur, 1), {k: len(v) for k, v in msgs.items()})

def pick(lst, n=3):
    idx = [int(i) for i in np.linspace(0, len(lst) - 1, n)]
    return [lst[i] for i in idx]

html = ["<meta charset=utf-8><body style='background:#111;color:#eee;font-family:sans-serif'><h2>%s</h2>" % os.path.basename(bag.rstrip('/'))]
# color
for i, (ts, data, top) in enumerate(pick(msgs["color"])):
    m = deserialize_message(data, get_message(types[top]))
    fn = "color%d.jpg" % i
    open(os.path.join(out, fn), "wb").write(bytes(m.data))
    html.append("<div style='display:inline-block;margin:4px'>컬러 %.0f s<br><img src='%s' width=420></div>" % ((ts - t0) / 1e9, fn))
html.append("<br>")
# depth (compressedDepth: 12-byte header + PNG)
for i, (ts, data, top) in enumerate(pick(msgs["depth"])):
    m = deserialize_message(data, get_message(types[top]))
    raw = bytes(m.data); fmt = m.format
    png = raw[12:]
    a, b = struct.unpack("<ff", raw[4:12])
    im = np.array(Image.open(io.BytesIO(png))).astype(np.float32)
    if "32FC1" in fmt:
        with np.errstate(divide="ignore", invalid="ignore"):
            d = a / (im - b)
        d[(im == 0) | ~np.isfinite(d)] = np.nan
    else:
        d = im / 1000.0
    v = d[np.isfinite(d)]
    fig = plt.figure(figsize=(4.2, 2.4), dpi=100); ax = fig.add_axes([0, 0, 1, 1]); ax.axis("off")
    ax.imshow(d, cmap="turbo", vmin=0, vmax=6); fn = "depth%d.png" % i
    fig.savefig(os.path.join(out, fn)); plt.close(fig)
    html.append("<div style='display:inline-block;margin:4px'>깊이 %.0f s (유효 %.0f%%, 중앙값 %.2f m, 0~6m)<br><img src='%s' width=420></div>" %
                ((ts - t0) / 1e9, 100 * v.size / d.size, float(np.median(v)) if v.size else -1, fn))
html.append("<br>")
# lidar: overlay of a few scans (base_link frame)
fig, axs = plt.subplots(1, 3, figsize=(12, 4), dpi=90)
for ax, (ts, data, top) in zip(axs, pick(msgs["scan"])):
    m = deserialize_message(data, get_message(types[top]))
    r_ = np.array(m.ranges); ang = m.angle_min + np.arange(len(r_)) * m.angle_increment
    ok = np.isfinite(r_) & (r_ > m.range_min) & (r_ < m.range_max)
    ax.scatter(r_[ok] * np.cos(ang[ok]), r_[ok] * np.sin(ang[ok]), s=1)
    ax.plot(0, 0, "r^"); ax.set_aspect("equal"); ax.set_title("/scan %.0f s" % ((ts - t0) / 1e9)); ax.grid(alpha=.3)
fig.savefig(os.path.join(out, "scan.png")); plt.close(fig)
html.append("<h3>라이다 /scan (로봇 기준, 빨간 삼각형=로봇, 앞=오른쪽)</h3><img src='scan.png'>")
# odom path + speed
o = msgs["odom"]
x = np.array([m.pose.pose.position.x for _, m in o]); y = np.array([m.pose.pose.position.y for _, m in o])
tt = np.array([(ts - t0) / 1e9 for ts, _ in o]); vx = np.array([np.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y) for _, m in o])
c = msgs["cmd"]; ct = np.array([(ts - t0) / 1e9 for ts, _ in c]); cv = np.array([np.hypot(m.linear.x, m.linear.y) for _, m in c])
fig, axs = plt.subplots(1, 2, figsize=(12, 4.2), dpi=90)
axs[0].plot(x, y, "-"); axs[0].plot(x[0], y[0], "go"); axs[0].plot(x[-1], y[-1], "rs"); axs[0].set_aspect("equal"); axs[0].grid(alpha=.3)
axs[0].set_title("/odom path (green=start, red=end)")
axs[1].plot(tt, vx, label="odom speed"); axs[1].plot(ct, cv, ".", ms=2, label="cmd_vel speed"); axs[1].legend(); axs[1].grid(alpha=.3); axs[1].set_title("speed (m/s)")
fig.savefig(os.path.join(out, "odom.png")); plt.close(fig)
path_len = float(np.sum(np.hypot(np.diff(x), np.diff(y))))
html.append("<h3>이동</h3><img src='odom.png'><p>경로 길이 약 %.1f m, 시작에서 끝까지 직선 %.1f m</p>" % (path_len, float(np.hypot(x[-1] - x[0], y[-1] - y[0]))))
open(os.path.join(out, "index.html"), "w").write("\n".join(html))
print("path_len", round(path_len, 2), "straight", round(float(np.hypot(x[-1]-x[0], y[-1]-y[0])), 2))
