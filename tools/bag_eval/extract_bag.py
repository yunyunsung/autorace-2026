import sys, os, json, numpy as np, cv2
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
bag, out = sys.argv[1], sys.argv[2]
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr','cdr'))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
meta = {'frames': [], 'tf': [], 'info': None}
tf_frames=set()
while r.has_next():
    topic, data, t = r.read_next()
    msg = deserialize_message(data, get_message(types[topic]))
    if topic == '/camera/color/image_raw':
        a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width*3].reshape(msg.height, msg.width, 3)
        if msg.encoding.lower() == 'rgb8': a = a[..., ::-1]
        i = len(meta['frames']); fn = f'{i:04d}.png'
        cv2.imwrite(os.path.join(out, 'frames', fn), a)
        meta['frames'].append({'file': fn, 'stamp': msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9, 'enc': msg.encoding})
    elif topic == '/camera/color/camera_info' and meta['info'] is None:
        meta['info'] = {'k': list(msg.k), 'w': msg.width, 'h': msg.height, 'd': list(msg.d)}
    elif topic == '/tf':
        for tr in msg.transforms:
            tf_frames.add((tr.header.frame_id, tr.child_frame_id))
            q = tr.transform.rotation; p = tr.transform.translation
            meta['tf'].append({'parent': tr.header.frame_id, 'child': tr.child_frame_id,
                               'stamp': tr.header.stamp.sec + tr.header.stamp.nanosec*1e-9,
                               'x': p.x, 'y': p.y, 'qz': q.z, 'qw': q.w, 'qx': q.x, 'qy': q.y})
json.dump(meta, open(os.path.join(out, 'meta.json'), 'w'))
print('frames', len(meta['frames']), 'enc', meta['frames'][0]['enc'], 'info', meta['info']['w'], meta['info']['h'], np.round(meta['info']['k'],1).tolist())
print('tf pairs', tf_frames)
