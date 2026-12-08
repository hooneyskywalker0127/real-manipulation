import sys, os, subprocess
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
bag, out = sys.argv[1], sys.argv[2]
d = out + "_frames"; os.makedirs(d, exist_ok=True)
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
T = "/zed/zed_node/left/image_rect_color/compressed"
r.set_filter(rosbag2_py.StorageFilter(topics=[T]))
n = 0; t0 = None; ts_list = []
while r.has_next():
    top, data, ts = r.read_next()
    m = deserialize_message(data, get_message(types[top]))
    open(f"{d}/{n:05d}.jpg", "wb").write(bytes(m.data)); ts_list.append(ts); n += 1
dur = (ts_list[-1] - ts_list[0]) / 1e9
fps = n / dur
print("frames", n, "duration", round(dur, 1), "fps", round(fps, 2), flush=True)
subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", f"{fps:.3f}", "-i", f"{d}/%05d.jpg", "-r", "30",
                "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", out], check=True)
print("wrote", out)
