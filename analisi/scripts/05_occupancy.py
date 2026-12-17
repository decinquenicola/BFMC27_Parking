"""Passo 5: occupancy grid log-odds dal LiDAR (odometria corretta) e fusione col mosaico BEV.
Laser in base_footprint: x = 0.13 + 0.15 = 0.28 m (tf_static)."""
import sys, os, json, math, numpy as np, cv2
cache, run, out = sys.argv[1], sys.argv[2], sys.argv[3]
P = json.load(open(f'{cache}/mosaic_{run}.json')); K, ROT = P['K'], P['ROT']; LAG_L = 0.10; LX = 0.28; RG = 0.02
D = np.load(f'{cache}/{run}.npz'); o = D['odo']; st = D['scan_t']
Xo = K*(np.interp(st-LAG_L, o[:,0], o[:,1])-o[0,1]); Yo = K*(np.interp(st-LAG_L, o[:,0], o[:,2])-o[0,2]); TH = np.interp(st-LAG_L, o[:,0], np.unwrap(o[:,3]))-ROT
c, s = math.cos(-ROT), math.sin(-ROT); X = c*Xo-s*Yo; Y = s*Xo+c*Yo
# griglia: stessa orientazione del mosaico, estesa a +-4 m attorno alla traiettoria
gx0, gy1 = X.min()-4, Y.max()+4; GW, GH = int((X.max()+4-gx0)/RG), int((gy1-(Y.min()-4))/RG)
L = np.zeros((GH, GW), np.float32); LF, LO, LMIN, LMAX = -0.4, 0.85, -2.0, 3.5
tp = lambda x, y: (int((x-gx0)/RG), int((gy1-y)/RG))
for k in range(len(st)):
    r = D['scan_r'][k][:D['scan_n'][k]]; a = D['scan_a0'][k]+D['scan_da'][k]*np.arange(len(r))
    ok = np.isfinite(r) & (r > 0.15); hit = ok & (r < 6.0)
    ck, sk = math.cos(TH[k]), math.sin(TH[k]); lx, ly = X[k]+ck*LX, Y[k]+sk*LX
    rr = np.where(ok, np.minimum(r, 6.0), 0); px = lx+np.cos(a+TH[k])*rr; py = ly+np.sin(a+TH[k])*rr
    free = np.zeros_like(L, np.uint8); o0 = tp(lx, ly)
    for x, y, h in zip(px[ok], py[ok], hit[ok]): cv2.line(free, o0, tp(x, y), 1, 1)
    occ = np.zeros_like(free)
    for x, y in zip(px[hit], py[hit]):
        q = tp(x, y)
        if 0 <= q[0] < GW and 0 <= q[1] < GH: occ[q[1], q[0]] = 1
    free[occ > 0] = 0; L += LF*free + LO*occ; np.clip(L, LMIN, LMAX, out=L)
prob = 1-1/(1+np.exp(L)); np.save(f'{cache}/occ_{run}.npy', L)
img = np.full((GH, GW, 3), 128, np.uint8); img[L < -0.5] = 255; img[L > 1.0] = 0
for x, y in zip(X[::3], Y[::3]): cv2.circle(img, tp(x, y), 1, (0, 160, 0), -1)
cv2.imwrite(f'{out}/occupancy_{run}.png', img)
# fusione: griglia ricampionata sulla tela del mosaico (risoluzione 5 mm)
mos = cv2.imread(f'{out}/mosaico_{run}.png'); MH, MW = mos.shape[:2]; R5 = P['res']
Mx = np.float32([[R5/RG, 0, (P['xmin']-gx0)/RG], [0, R5/RG, (gy1-P['ymax'])/RG]])
Lm = cv2.warpAffine(L, Mx, (MW, MH), flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP, borderValue=0)
fus = mos.copy(); base = (mos.sum(2) == 0)
fus[base & (Lm < -0.5)] = (60, 60, 60); fus[Lm > 1.0] = (0, 0, 255)
lines = json.load(open(f'{out}/linee_{run}.json'))
cv2.imwrite(f'{out}/fusione_{run}.png', fus)
occ_n = int((L > 1.0).sum()); free_n = int((L < -0.5).sum())
print(f'{run}: griglia {GW}x{GH} celle da {RG*100:.0f} cm, occupate {occ_n}, libere {free_n}')
json.dump(dict(gx0=gx0, gy1=gy1, res=RG), open(f'{cache}/occ_{run}.json', 'w'))
