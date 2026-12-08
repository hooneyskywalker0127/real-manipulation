#!/usr/bin/env python3
# Read-only web page: the ZED head camera (left, already JPEG) as MJPEG on :8099.  http://<robot ip>:8099
import threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
TOPIC = '/zed/zed_node/left/image_rect_color/compressed'
last = {'jpg': None, 't': 0}
class N(Node):
    def __init__(s):
        super().__init__('cam_page'); s.create_subscription(CompressedImage, TOPIC, s.cb, qos_profile_sensor_data)
    def cb(s, m): last['jpg'] = bytes(m.data); last['t'] = time.time()
class H(BaseHTTPRequestHandler):
    def log_message(s, *a): pass
    def do_GET(s):
        if s.path.startswith('/stream'):
            s.send_response(200); s.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=f'); s.end_headers()
            try:
                seen = 0
                while True:
                    if last['jpg'] and last['t'] != seen:
                        seen = last['t']; j = last['jpg']
                        s.wfile.write(b'--f\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n' % len(j) + j + b'\r\n')
                    time.sleep(0.05)
            except Exception: return
        body = b'<html><body style="margin:0;background:#111"><img src="/stream" style="width:100%"></body></html>'
        s.send_response(200); s.send_header('Content-Type', 'text/html'); s.end_headers(); s.wfile.write(body)
rclpy.init(); n = N()
threading.Thread(target=lambda: rclpy.spin(n), daemon=True).start()
ThreadingHTTPServer(('0.0.0.0', 8099), H).serve_forever()
