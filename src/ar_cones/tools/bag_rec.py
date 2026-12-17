# bag_check.sh 가 띄움. /cones/bev + /cones/debug + 카메라 → 디버그 줄 전부 log.txt, 0.5초마다 [카메라 | BEV] 그림 f###.jpg
import sys, os, time, numpy as np, cv2, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CompressedImage
from std_msgs.msg import String
out = sys.argv[1]; os.makedirs(out, exist_ok=True)
class R(Node):
    def __init__(s):
        super().__init__('rec')
        s.cam = None; s.last_save = 0.0; s.n = 0; s.dbg = ''
        s.log = open(os.path.join(out, 'log.txt'), 'w')
        s.create_subscription(CompressedImage, '/camera/color/image_raw/compressed', s.on_cam, qos_profile_sensor_data)
        s.create_subscription(String, '/cones/debug', s.on_dbg, 50)
        s.create_subscription(Image, '/cones/bev', s.on_bev, 10)
    def on_cam(s, m):
        s.cam = m
    def on_dbg(s, m):
        s.log.write('%.2f %s\n' % (time.time(), m.data)); s.log.flush()
    def on_bev(s, m):
        now = time.time()
        if now - s.last_save < 0.5: return
        s.last_save = now
        bev = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, 3)
        if s.cam is not None:
            cam = cv2.imdecode(np.frombuffer(bytes(s.cam.data), np.uint8), cv2.IMREAD_COLOR)
            cam = cv2.resize(cam, (int(cam.shape[1] * bev.shape[0] / cam.shape[0]), bev.shape[0]))
            img = np.hstack([cam, bev])
        else:
            img = bev
        cv2.imwrite(os.path.join(out, 'f%03d.jpg' % s.n), img); s.n += 1
rclpy.init(); rclpy.spin(R())
