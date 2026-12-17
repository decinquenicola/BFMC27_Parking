"""Passo 4c: Hough sul nastro blu frame per frame (immagini nitide), segmenti riportati in coordinate mondo e raggruppati."""
import sys, os, json, math, numpy as np, cv2
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); from common import *
cache, run, out = sys.argv[1], sys.argv[2], sys.argv[3]
P = json.load(open(f'{cache}/mosaic_{run}.json')); S, V0, K, LAG, ROT, RES = P['S'], P['V0'], P['K'], P['LAG'], P['ROT'], P['res']; U0 = W/2
D = np.load(f'{cache}/{run}.npz'); F = np.load(f'{cache}/{run}_bev.npy', mmap_mode='r'); bt = D['bev_t']; o = D['odo']
Xo = K*(np.interp(bt-LAG, o[:,0], o[:,1])-o[0,1]); Yo = K*(np.interp(bt-LAG, o[:,0], o[:,2])-o[0,2]); TH = np.interp(bt-LAG, o[:,0], np.unwrap(o[:,3])) - ROT
c, s = math.cos(-ROT), math.sin(-ROT); X = c*Xo - s*Yo; Y = s*Xo + c*Yo
roi = np.zeros((H, W), np.uint8); roi[8:145, 140:315] = 1
segw = []
for k in range(0, len(bt), 2):
    im = np.array(F[k]); m = (blue_mask(im) & valid_mask(im, 5)).astype(np.uint8)*roi*255
    L = cv2.HoughLinesP(m, 1, np.pi/360, threshold=20, minLineLength=18, maxLineGap=6)
    if L is None: continue
    ck, sk = math.cos(TH[k]), math.sin(TH[k])
    for u1, v1, u2, v2 in L.reshape(-1, 4):
        pts = []
        for u, v in [(u1, v1), (u2, v2)]:
            xv, yv = (V0-v)/S, (U0-u)/S; pts += [X[k]+ck*xv-sk*yv, Y[k]+sk*xv+ck*yv]
        segw.append(pts + [k])
segw = np.array(segw); np.save(f'{cache}/segw_{run}.npy', segw)
d = segw[:, 2:4]-segw[:, 0:2]; ang = (np.degrees(np.arctan2(d[:,1], d[:,0]))+180) % 180; ln = np.hypot(d[:,0], d[:,1])
along = np.minimum(ang, 180-ang) < 12; trans = np.abs(ang-90) < 12
mid = 0.5*(segw[:, 0:2]+segw[:, 2:4])
def clusters(vals, w, bw=0.01, minw=0.3):
    b = np.arange(vals.min()-0.05, vals.max()+0.05, bw); h, _ = np.histogram(vals, b, weights=w)
    h = np.convolve(h, [1,2,3,2,1], 'same'); out_ = []
    for i in range(2, len(h)-2):
        if h[i] == h[i-2:i+3].max() and h[i] > minw:
            sel = np.abs(vals-b[i]) < 0.025; out_.append((float(np.average(vals[sel], weights=w[sel])), float(h[i]), sel))
    return out_
print(f'{run}: segmenti {len(segw)} (lungo strada {along.sum()}, trasversali {trans.sum()})')
res = dict(lungo=[], trasv=[])
for val, wt, sel in clusters(mid[along, 1], ln[along], minw=0.5):
    xs = segw[along][sel][:, [0, 2]]; res['lungo'].append(dict(y=val, peso=wt, x_da=float(xs.min()), x_a=float(xs.max())))
for val, wt, sel in clusters(mid[trans, 0], ln[trans], minw=0.2):
    ys = segw[trans][sel][:, [1, 3]]; res['trasv'].append(dict(x=val, peso=wt, y_da=float(ys.min()), y_a=float(ys.max())))
for r in res['lungo']: print(f"  linea lungo strada  y={r['y']:+.3f} m  da x={r['x_da']:.2f} a {r['x_a']:.2f}  peso {r['peso']:.1f}")
for r in res['trasv']: print(f"  linea trasversale   x={r['x']:+.3f} m  da y={r['y_da']:+.2f} a {r['y_a']:+.2f}  peso {r['peso']:.1f}")
json.dump(res, open(f'{out}/linee_{run}.json', 'w'), indent=1)
# disegno sul mosaico
mos = cv2.imread(f'{out}/mosaico_{run}.png'); tp = lambda x, y: (int((x-P['xmin'])/RES), int((P['ymax']-y)/RES))
for (x1, y1, x2, y2, k), a, t in zip(segw, along, trans):
    cv2.line(mos, tp(x1, y1), tp(x2, y2), (0,255,255) if a else ((0,0,255) if t else (255,0,255)), 1)
for p in P['traj']: cv2.circle(mos, (int(p[0]), int(p[1])), 1, (0,255,0), -1)
cv2.imwrite(f'{out}/linee_{run}.png', mos)
