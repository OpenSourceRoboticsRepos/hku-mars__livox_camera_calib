#!/usr/bin/env python3
"""Convert one ROS1 bag of Koide's livox dataset into MFCalib inputs:
accumulated point cloud (binary PCD, x y z intensity) + one camera image (PNG)."""
import sys, os
import numpy as np
import rosbag
import cv2
from sensor_msgs import point_cloud2

bag_path, out_dir = sys.argv[1], sys.argv[2]
max_sec = float(sys.argv[3]) if len(sys.argv) > 3 else 30.0
os.makedirs(out_dir, exist_ok=True)
bag = rosbag.Bag(bag_path)
info = bag.get_type_and_topic_info().topics
print("[prepare] topics:", {k: (v.msg_type, v.message_count) for k, v in info.items()})
pts, t0, img_done = [], None, False
for topic, msg, t in bag.read_messages(topics=["/livox/points", "/image"]):
    if topic == "/image" and not img_done:
        enc = msg.encoding
        buf = np.frombuffer(msg.data, dtype=np.uint8)
        if enc in ("mono8", "8UC1"):
            img = buf.reshape(msg.height, msg.step)[:, :msg.width]
        elif enc in ("bgr8", "rgb8"):
            img = buf.reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
            if enc == "rgb8":
                img = img[:, :, ::-1]
        elif enc.startswith("bayer"):
            raw = buf.reshape(msg.height, msg.step)[:, :msg.width]
            code = {"bayer_rggb8": cv2.COLOR_BayerBG2BGR, "bayer_bggr8": cv2.COLOR_BayerRG2BGR,
                    "bayer_gbrg8": cv2.COLOR_BayerGR2BGR, "bayer_grbg8": cv2.COLOR_BayerGB2BGR}[enc]
            img = cv2.cvtColor(raw, code)
        else:
            raise SystemExit("unsupported image encoding " + enc)
        cv2.imwrite(os.path.join(out_dir, "scene.png"), np.ascontiguousarray(img))
        print("[prepare] image", enc, msg.width, "x", msg.height)
        img_done = True
    elif topic == "/livox/points":
        if t0 is None:
            t0 = t.to_sec()
        if t.to_sec() - t0 > max_sec:
            continue
        a = np.array(list(point_cloud2.read_points(msg, field_names=("x", "y", "z", "intensity"), skip_nans=True)),
                     dtype=np.float32)
        if a.size:
            pts.append(a)
bag.close()
P = np.concatenate(pts)
P = P[np.linalg.norm(P[:, :3], axis=1) > 0.1]
n = P.shape[0]
hdr = ("# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n"
       "WIDTH %d\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\nDATA binary\n" % (n, n))
with open(os.path.join(out_dir, "scene.pcd"), "wb") as f:
    f.write(hdr.encode())
    f.write(P.astype(np.float32).tobytes())
print("[prepare] %d points accumulated over <= %.0f s -> %s" % (n, max_sec, out_dir))
