"""Passo 4: mosaico metrico della BEV con odometria corretta (scala K, ritardo camera LAG).
Pixel BEV -> veicolo (base_footprint): x = (V0 - v)/S, y = (U0 - u)/S."""
import sys, os, json, math, numpy as np, cv2
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); from common import *
cache, run, out = sys.argv[1], sys.argv[2], sys.argv[3]
S, V0, U0, K, LAG, RES = 222.0, 254.0, W/2, 0.53, 0.60, 0.005
if len(sys.argv) > 4: S, V0, K, LAG = map(float, sys.argv[4:8])   # parametri per altra auto
ROI = (slice(8, 145), slice(140, 315))     # zona centrale/destra, dove la scala e' piu' uniforme
D = np.load(f'{cache}/{run}.npz'); F = np.load(f'{cache}/{run}_bev.npy', mmap_mode='r'); bt = D['bev_t']; o = D['odo']
x0, y0 = o[0,1], o[0,2]
Xo = K*(np.interp(bt-LAG, o[:,0], o[:,1])-x0); Yo = K*(np.interp(bt-LAG, o[:,0], o[:,2])-y0); TH = np.interp(bt-LAG, o[:,0], np.unwrap(o[:,3]))
mv = np.hypot(np.diff(Xo), np.diff(Yo)) > 1e-4; ROT = float(np.median(TH[:-1][mv][:150]))   # direzione della strada = rotta iniziale
cR, sR = math.cos(-ROT), math.sin(-ROT); X = cR*Xo - sR*Yo; Y = sR*Xo + cR*Yo; TH = TH - ROT
# estensione della tela
corners = []
for k in range(0, len(bt), 20):
    c, s = math.cos(TH[k]), math.sin(TH[k])
    for u, v in [(0,0),(W,0),(0,H),(W,H)]:
        vx, vy = (V0-v)/S, (U0-u)/S; corners.append((X[k]+c*vx-s*vy, Y[k]+s*vx+c*vy))
corners = np.array(corners); xmin, ymin = corners.min(0)-0.1; xmax, ymax = corners.max(0)+0.1
CW, CH = int((xmax-xmin)/RES), int((ymax-ymin)/RES)
# tela: colonna = x mondo, riga = -y mondo (vista dall'alto, x a destra)
acc = np.zeros((CH, CW, 3), np.float32); cnt = np.zeros((CH, CW), np.float32)
def canvas_from_bev(k):   # matrice 2x3 pixel BEV -> pixel tela
    c, s = math.cos(TH[k]), math.sin(TH[k])
    A = np.array([[0, -1/S, U0/S], [-1/S, 0, V0/S]])            # (u,v,1) -> (y_v, x_v)? riordino sotto
    # veicolo: xv = (V0 - v)/S ; yv = (U0 - u)/S
    M_v = np.array([[0, -1/S, V0/S], [-1/S, 0, U0/S], [0, 0, 1]])  # (u,v,1)->(xv,yv,1)
    M_w = np.array([[c, -s, X[k]], [s, c, Y[k]], [0, 0, 1]])
    M_c = np.array([[1/RES, 0, -xmin/RES], [0, -1/RES, ymax/RES], [0, 0, 1]])
    return (M_c @ M_w @ M_v)[:2]
mask_roi = np.zeros((H, W), np.uint8); mask_roi[ROI] = 255
step = 2
for k in range(0, len(bt), step):
    im = np.array(F[k]).astype(np.float32); m = (valid_mask(np.array(F[k]), 5).astype(np.uint8)*mask_roi).astype(np.float32)/255
    M = canvas_from_bev(k)
    acc += cv2.warpAffine(im*m[...,None], M, (CW, CH)); cnt += cv2.warpAffine(m, M, (CW, CH))
mos = (acc/np.maximum(cnt, 1e-3)[...,None]).clip(0,255).astype(np.uint8); mos[cnt < 0.5] = 0
cv2.imwrite(f'{out}/mosaico_{run}.png', mos)
# traiettoria del base_footprint sulla tela
traj = np.c_[(X-xmin)/RES, (ymax-Y)/RES]
json.dump(dict(ROT=ROT, xmin=xmin, ymax=ymax, res=RES, S=S, V0=V0, K=K, LAG=LAG, traj=traj[::5].tolist()), open(f'{cache}/mosaic_{run}.json','w'))
print(run, 'tela', CW, 'x', CH, 'px =', round(CW*RES,2), 'x', round(CH*RES,2), 'm')
