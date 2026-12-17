"""Omografia immagine raddrizzata -> pavimento per agganciamento alle fughe.
Init: 4 incroci (px immagine raddrizzata) di una piastrella doppia (2 file da 11 cm, 1 colonna da 21 cm).
Poi: rette della griglia previste -> ricerca della fuga lungo la normale -> minimi quadrati robusti su H.
Uso: python3 07b_ground_fit.py <intrinseci.yaml> <img.png> <out_prefix> x1,y1,x2,y2,x3,y3,x4,y4
     punti: (sx,vicino) (dx,vicino) (sx,lontano+2 file) (dx,lontano+2 file)"""
import sys, numpy as np, cv2, yaml
from scipy.optimize import least_squares
cy = yaml.safe_load(open(sys.argv[1])); K = np.array(cy['camera_matrix']['data']).reshape(3, 3); D = np.array(cy['distortion_coefficients']['data'])
img = cv2.imread(sys.argv[2]); out = sys.argv[3]; q = np.float32(sys.argv[4].split(',')).reshape(4, 2) if sys.argv[4].count(',') == 7 else None
PX, PY = 0.21, 0.11
u = cv2.undistort(img, K, D, None, K); g = cv2.cvtColor(u, cv2.COLOR_BGR2GRAY).astype(np.float32); Hh, Ww = g.shape
hsv = cv2.cvtColor(u, cv2.COLOR_BGR2HSV); blue = cv2.dilate(cv2.inRange(hsv, (95, 80, 40), (130, 255, 255)), np.ones((21, 21), np.uint8)) > 0
roi = np.zeros(g.shape, np.uint8); roi[330:, :] = 1; cv2.fillPoly(roi, [np.int32([[250, 1296], [560, 1020], [1650, 1005], [1980, 1296]])], 0); roi[blue] = 0
th = cv2.morphologyEx(cv2.GaussianBlur(g, (5, 5), 0), cv2.MORPH_TOPHAT, cv2.getStructuringElement(cv2.MORPH_RECT, (41, 41)))
H = cv2.getPerspectiveTransform(q, np.float32([[0, 0], [PX, 0], [0, 2*PY], [PX, 2*PY]])) if len(sys.argv[4].split(',')) == 8 else None
if H is None: H = np.load(sys.argv[4])  # init da omografia di un altro frame
def tf(Hm, p): p = np.c_[p, np.ones(len(p))] @ Hm.T; return p[:, :2]/p[:, 2:]
def collect(H, ext, win):
    Hi = np.linalg.inv(H); obs = []
    # estensione in metri attorno all'origine
    xs = np.arange(-ext[0], ext[0]+1e-9, 0.01); ys = np.arange(ext[1], ext[2]+1e-9, 0.01)
    for kind, vals, along in [('x', np.arange(-round(ext[0]/PX), round(ext[0]/PX)+1)*PX, ys), ('y', np.arange(round(ext[1]/PY), round(ext[2]/PY)+1)*PY, xs)]:
        for v in vals:
            G = np.c_[np.full(len(along), v), along] if kind == 'x' else np.c_[along, np.full(len(along), v)]
            P = tf(Hi, G); d = np.gradient(P, axis=0); n = np.c_[-d[:, 1], d[:, 0]]; n /= np.linalg.norm(n, axis=1, keepdims=True)+1e-9
            for p, nn in zip(P, n):
                if not (5 < p[0] < Ww-5 and 335 < p[1] < Hh-5) or not roi[int(p[1]), int(p[0])]: continue
                ts = np.arange(-win, win+1); pts = p[None, :] + ts[:, None]*nn[None, :]
                ok = (pts[:, 0] > 0) & (pts[:, 0] < Ww-1) & (pts[:, 1] > 0) & (pts[:, 1] < Hh-1)
                if ok.sum() < len(ts): continue
                prof = cv2.remap(th, pts[:, 0:1].astype(np.float32), pts[:, 1:2].astype(np.float32), cv2.INTER_LINEAR).ravel()
                i = int(np.argmax(prof))
                if 0 < i < len(prof)-1 and prof[i] > 12 and prof[i] > 2.5*np.median(prof):
                    a, b, c = prof[i-1], prof[i], prof[i+1]; dd = 0.5*(a-c)/(a-2*b+c) if (a-2*b+c) < 0 else 0
                    obs.append((*(p + (ts[i]+dd)*nn), 0 if kind == 'x' else 1, v))
    return np.array(obs)
def fit(H, obs):
    def res(h):
        Hm = np.r_[h, 1].reshape(3, 3); G = tf(Hm, obs[:, :2]); return np.where(obs[:, 2] == 0, G[:, 0]-obs[:, 3], G[:, 1]-obs[:, 3])
    r = least_squares(res, (H/H[2, 2]).ravel()[:8], loss='soft_l1', f_scale=0.004)
    return np.r_[r.x, 1].reshape(3, 3), res(r.x)
for ext, win in [((0.25, -0.05, 0.35), 20), ((0.45, -0.10, 0.6), 14), ((0.7, -0.15, 0.9), 10), ((1.0, -0.2, 1.3), 8), ((1.2, -0.25, 1.8), 7), ((1.4, -0.3, 2.4), 6)]:
    obs = collect(H, ext, win)
    if len(obs) < 30: print('pochi punti', len(obs)); continue
    H, r = fit(H, obs)
    print(f'estensione ±{ext[0]:.2f} x [{ext[1]:.2f},{ext[2]:.2f}] m: punti {len(obs)}, residuo mediana {np.median(np.abs(r))*1000:.1f} mm, p90 {np.percentile(np.abs(r),90)*1000:.1f} mm')
np.save(out+'_H.npy', H); np.save(out+'_obs.npy', obs)
# controllo visivo: griglia prevista sull'immagine + vista dall'alto a 2 mm/px
vis = u.copy(); Hi = np.linalg.inv(H)
for v in np.arange(-7, 8)*PX:
    P = tf(Hi, np.c_[np.full(300, v), np.linspace(-0.3, 2.4, 300)]); P = P[(P[:, 1] > 330)]; cv2.polylines(vis, [np.int32(P)], False, (0, 0, 255), 2)
for v in np.arange(-2, 23)*PY:
    P = tf(Hi, np.c_[np.linspace(-1.5, 1.5, 300), np.full(300, v)]); P = P[(P[:, 1] > 330) & (P[:, 1] < Hh)]; cv2.polylines(vis, [np.int32(P)], False, (0, 255, 0), 2)
cv2.imwrite(out+'_griglia.png', cv2.resize(vis, None, fx=0.4, fy=0.4))
R = 0.002; T = np.array([[1/R, 0, 1.2/R], [0, -1/R, 2.4/R], [0, 0, 1]])
cv2.imwrite(out+'_dallalto.png', cv2.warpPerspective(u, T @ H, (int(2.4/R), int(2.7/R))))
