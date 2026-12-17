#!/usr/bin/env python3
"""Salva frame di /cam0_frame_topic solo quando vede la scacchiera."""
import os, time, argparse, numpy as np, cv2, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

class Cap(Node):
    def __init__(s, a):
        super().__init__('calib_capture'); s.a = a; s.k = 0; s.last = 0.0
        os.makedirs(a.out, exist_ok=True)
        s.create_subscription(Image, '/cam0_frame_topic', s.cb, qos_profile_sensor_data)
        print(f'In attesa di immagini... salvo in {a.out}', flush=True)
    def cb(s, m):
        if time.time() - s.last < s.a.period or s.k >= s.a.n: return
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
        g = cv2.cvtColor(cv2.resize(img, None, fx=0.5, fy=0.5), cv2.COLOR_BGR2GRAY)
        ok, _ = cv2.findChessboardCorners(g, (9, 6), cv2.CALIB_CB_FAST_CHECK | cv2.CALIB_CB_ADAPTIVE_THRESH)
        if not ok:
            print('scacchiera NON vista               ', end='\r', flush=True); return
        s.k += 1; s.last = time.time()
        cv2.imwrite(f'{s.a.out}/img_{s.k:03d}.png', img, [cv2.IMWRITE_PNG_COMPRESSION, 1])
        print(f'SALVATA {s.k}/{s.a.n}  -> cambia posizione          ', flush=True)
        if s.k >= s.a.n: print('Fatto.', flush=True); raise SystemExit

ap = argparse.ArgumentParser()
ap.add_argument('--n', type=int, default=40)
ap.add_argument('--period', type=float, default=1.5)
ap.add_argument('--out', default=os.path.expanduser('~/calib/lente'))
a = ap.parse_args(); rclpy.init(); node = Cap(a)
try: rclpy.spin(node)
except (SystemExit, KeyboardInterrupt): pass
finally: node.destroy_node(); rclpy.try_shutdown()
