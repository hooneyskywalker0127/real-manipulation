import sys
from collections import Counter
import rosbag2_py
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
size, n = Counter(), Counter()
while r.has_next():
    t, d, _ = r.read_next(); size[t] += len(d); n[t] += 1
tot = sum(size.values())
for t, b in size.most_common():
    print("%-55s %8.0f MB  %5.1f%%  %8d msgs" % (t, b / 1e6, 100 * b / tot, n[t]))
print("total payload %.0f MB" % (tot / 1e6))
