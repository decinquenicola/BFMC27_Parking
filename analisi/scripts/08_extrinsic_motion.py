"""Asse di marcia e posizione dell'asse posteriore nella mappa a terra, dal moto dei frame cam0.
Vista dall'alto (5 mm/px) con l'omografia H fissa (camera solidale all'auto); ECC euclideo fra frame consecutivi.
Tratti dritti -> direzione di marcia. Curve -> centro di rotazione (giace sull'asse posteriore)."""
import sys, pathlib, json, numpy as np, cv2, yaml
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore
cy = yaml.safe_load(open(sys.argv[1])); K = np.array(cy['camera_matrix']['data']).reshape(3, 3); D = np.array(cy['distortion_coefficients']['data'])
H = np.load(sys.argv[2]); out = sys.argv[3]; bags = sys.argv[4:]
R_, X0, X1, Y0, Y1 = 0.005, -0.9, 0.9, -0.05, 1.6        # area della vista dall'alto (metri, coordinate griglia)
T = np.array([[1/R_, 0, -X0/R_], [0, -1/R_, Y1/R_], [0, 0, 1]]); M = T @ H; sz = (int((X1-X0)/R_), int((Y1-Y0)/R_))
mx, my = cv2.initUndistortRectifyMap(K, D, None, K, (2304, 1296), cv2.CV_32FC1)
valid = cv2.warpPerspective(np.ones((1296, 2304), np.uint8)*255, M, sz)
hood = np.zeros((1296, 2304), np.uint8); hood[:420] = 255; cv2.fillPoly(hood, [np.int32([[250, 1296], [560, 1020], [1650, 1005], [1980, 1296]])], 255)
valid[cv2.warpPerspective(hood, M, sz) > 0] = 0; valid = cv2.erode(valid, np.ones((9, 9), np.uint8))
rows = []
for bag in bags:
    prev = None
    with AnyReader([pathlib.Path(bag)], default_typestore=get_typestore(Stores.ROS2_HUMBLE)) as r:
        for c, t, raw in r.messages(connections=[c for c in r.connections if c.topic == '/cam0_frame_topic']):
            x = r.deserialize(raw, c.msgtype); img = np.frombuffer(x.data, np.uint8).reshape(x.height, x.width, -1)
            top = cv2.cvtColor(cv2.warpPerspective(cv2.remap(img, mx, my, cv2.INTER_LINEAR), M, sz), cv2.COLOR_BGR2GRAY).astype(np.float32)
            top = cv2.GaussianBlur(top, (5, 5), 0); t = t/1e9
            if prev is not None and t - prev[0] < 0.35:
                W0 = np.eye(2, 3, dtype=np.float32)
                try:
                    cc, Wm = cv2.findTransformECC(prev[1], top, W0, cv2.MOTION_EUCLIDEAN, (3, 100, 1e-6), valid, 5)
                    rows.append((bag[-9:], prev[0], t, cc, float(np.degrees(np.arctan2(Wm[1, 0], Wm[0, 0]))), *Wm.ravel()))
                except cv2.error: pass
            prev = (t, top)
    print(bag, 'coppie', sum(1 for q in rows if q[0] == bag[-9:]), flush=True)
np.save(out+'_moto_'+bags[0].rstrip('/').split('/')[-1]+'.npy', np.array([q[3:] for q in rows], float))
