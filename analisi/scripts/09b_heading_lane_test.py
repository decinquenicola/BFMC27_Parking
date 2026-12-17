"""Test dell'orientamento: nei tratti dritti a velocita' costante (lane keeping) le linee blu devono essere
parallele all'asse auto. Per ogni ipotesi di heading, angolo medio delle linee blu nella vista dall'alto."""
import sys, pathlib, numpy as np, cv2, yaml
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore
cy = yaml.safe_load(open(sys.argv[1])); K = np.array(cy['camera_matrix']['data']).reshape(3, 3); D = np.array(cy['distortion_coefficients']['data'])
H = np.load(sys.argv[2]); cache = sys.argv[3]; bags = sys.argv[4:]
mx, my = cv2.initUndistortRectifyMap(K, D, None, K, (2304, 1296), cv2.CV_32FC1)
R_ = 0.005; X0, X1, Y0, Y1 = -0.9, 0.9, 0.0, 1.5
T = np.array([[1/R_, 0, -X0/R_], [0, -1/R_, Y1/R_], [0, 0, 1]]); M = T @ H; sz = (int((X1-X0)/R_), int((Y1-Y0)/R_))
ang = []
for bag in bags:
    name = bag.rstrip('/').split('/')[-1]; Dd = np.load(f'{cache}/{name}.npz'); e = Dd['enc']; o = Dd['odo']; yw = np.unwrap(o[:, 3])
    with AnyReader([pathlib.Path(bag)], default_typestore=get_typestore(Stores.ROS2_HUMBLE)) as r:
        for c, t, raw in r.messages(connections=[c for c in r.connections if c.topic == '/cam0_frame_topic']):
            t = t/1e9; m = (e[:, 0] > t-2.0) & (e[:, 0] < t); mo = (o[:, 0] > t-2.5) & (o[:, 0] < t+2.5)
            if m.sum() < 50 or e[m, 1].min() < 0.12 or mo.sum() < 20 or np.ptp(yw[mo]) > np.radians(12): continue
            x = r.deserialize(raw, c.msgtype); img = np.frombuffer(x.data, np.uint8).reshape(x.height, x.width, -1)
            top = cv2.warpPerspective(cv2.remap(img, mx, my, cv2.INTER_LINEAR), M, sz)
            b = cv2.inRange(cv2.cvtColor(top, cv2.COLOR_BGR2HSV), (95, 80, 40), (130, 255, 255))
            L = cv2.HoughLinesP(b, 1, np.pi/720, 60, minLineLength=120, maxLineGap=20)
            if L is None: continue
            for x1, y1, x2, y2 in L.reshape(-1, 4):
                a = np.degrees(np.arctan2(-(y2-y1), x2-x1)) % 180          # angolo in coordinate griglia (x destra, y avanti)
                if 60 < a < 120: ang.append((name, t, a, np.hypot(x2-x1, y2-y1)))
A = np.array([(q[2], q[3]) for q in ang])
print('segmenti blu nei tratti dritti:', len(A), '| frame:', len(set((q[0], q[1]) for q in ang)))
w = A[:, 1]; a = A[:, 0]; med = np.median(a); q1, q3 = np.percentile(a, [25, 75])
print(f'direzione delle linee blu nella griglia di riferimento: mediana {med:.2f} deg (IQR {q1:.2f}..{q3:.2f}), media pesata {np.average(a, weights=w):.2f}')
print('confronto: ipotesi moto 93.58 deg, ipotesi simmetria 88.62 deg')
for name in sorted(set(q[0] for q in ang)):
    s = np.array([q[2] for q in ang if q[0] == name]); print(f'  {name}: n={len(s)}, mediana {np.median(s):.2f}')
