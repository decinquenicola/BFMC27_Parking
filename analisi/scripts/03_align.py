"""Passo 3: allineamento fra frame BEV. Confronta odometria, phaseCorrelate ed ECC (inizializzato da odometria).
Convenzione pixel: u verso destra, v verso il basso; avanti veicolo = -v, sinistra = -u.
(U0,V0) = pixel dell'origine base_footprint (asse posteriore), V0 stimato qui dai tratti in curva."""
import sys, os, json, math, numpy as np, cv2
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); from common import *
cache, run = sys.argv[1], sys.argv[2]; S = float(sys.argv[3]) if len(sys.argv) > 3 else 1/MPP
V0 = float(sys.argv[4]) if len(sys.argv) > 4 else H + 0.10*S; U0 = W/2; GAP = 0.06
K = float(sys.argv[5]) if len(sys.argv) > 5 else 1.0      # correzione scala odometria
LAG = float(sys.argv[6]) if len(sys.argv) > 6 else 0.0    # ritardo camera rispetto all'encoder [s]
D = np.load(f'{cache}/{run}.npz'); F = np.load(f'{cache}/{run}_bev.npy', mmap_mode='r')
bt = D['bev_t']; o = D['odo']
X = K*np.interp(bt-LAG, o[:,0], o[:,1]); Y = K*np.interp(bt-LAG, o[:,0], o[:,2]); TH = np.interp(bt-LAG, o[:,0], np.unwrap(o[:,3]))
s = np.r_[0, np.cumsum(np.hypot(np.diff(X), np.diff(Y)))]
def pix2veh(p): return np.c_[(V0-p[:,1])/S, (U0-p[:,0])/S]
def veh2pix(q): return np.c_[U0-q[:,1]*S, V0-q[:,0]*S]
def odom_warp(i, j):   # pixel di frame i -> pixel di frame j
    dth = TH[i]-TH[j]; c, sn = math.cos(dth), math.sin(dth)
    cj, sj = math.cos(TH[j]), math.sin(TH[j]); dX, dY = X[i]-X[j], Y[i]-Y[j]
    t = np.array([cj*dX+sj*dY, -sj*dX+cj*dY])
    P = np.float32([[60,20],[260,20],[164,140]]); q = pix2veh(P) @ np.array([[c,sn],[-sn,c]]) + t
    return cv2.getAffineTransform(P, np.float32(veh2pix(q)))
def gray(i):
    im = np.array(F[i]); g = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY).astype(np.float32)
    return g, valid_mask(im, 11).astype(np.uint8)
rng = np.random.default_rng(0); out = []
idx = np.arange(len(bt)); cand = []
for i in idx:
    j = np.searchsorted(s, s[i]+GAP)
    if j < len(bt) and bt[j]-bt[i] < 1.5: cand.append((i, j))
cand = [cand[k] for k in sorted(rng.choice(len(cand), min(220, len(cand)), replace=False))]
crit = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 80, 1e-5)
pc = np.float32([164, 76])
for i, j in cand:
    gi, mi = gray(i); gj, mj = gray(j); Wo = odom_warp(i, j)
    po = Wo[:, :2] @ pc + Wo[:, 2]
    try:
        cc, We = cv2.findTransformECC(gi, gj, Wo.astype(np.float32).copy(), cv2.MOTION_EUCLIDEAN, crit, mi, 5)
        pe = We[:, :2] @ pc + We[:, 2]; ae = math.degrees(math.atan2(We[1,0], We[0,0]))
    except cv2.error:
        cc, pe, ae, We = np.nan, np.array([np.nan]*2), np.nan, None
    r0, r1, c0, c1 = 15, 135, 120, 280
    win = cv2.createHanningWindow((c1-c0, r1-r0), cv2.CV_32F)
    (du, dv), resp = cv2.phaseCorrelate(gi[r0:r1, c0:c1], gj[r0:r1, c0:c1], win)
    # centro di rotazione stimato dall'ECC (punto fisso)
    fix = None
    if We is not None and abs(ae) > 4:
        R = We[:, :2]; fix = np.linalg.solve(np.eye(2)-R, We[:, 2]).tolist()
    out.append(dict(i=int(i), j=int(j), ds=float(s[j]-s[i]), dth=math.degrees(TH[j]-TH[i]),
        rev=bool(np.dot([X[j]-X[i], Y[j]-Y[i]], [math.cos(TH[i]), math.sin(TH[i])]) < 0),
        odo=(po-pc).tolist(), ecc=(pe-pc).tolist(), ecc_ang=ae, ecc_cc=float(cc), odo_ang=math.degrees(math.atan2(Wo[1,0], Wo[0,0])),
        ph=[float(du), float(dv)], ph_resp=float(resp), fix=fix))
json.dump(out, open(f'{cache}/align_{run}_K{K}_L{LAG}.json', 'w'))
A = lambda k: np.array([r[k] for r in out], float)
ok = A('ecc_cc') > 0.6; e_o = A('ecc') - A('odo'); e_p = A('ph') - A('odo'); e_pe = A('ph') - A('ecc')
print(f'{run}: coppie {len(out)}, ECC convergente (cc>0.6) {ok.sum()}  | cc mediano {np.nanmedian(A("ecc_cc")):.3f}')
print(f'  |ECC-odom| centro immagine: mediana {np.nanmedian(np.linalg.norm(e_o[ok],axis=1)):.1f} px, p90 {np.nanpercentile(np.linalg.norm(e_o[ok],axis=1),90):.1f} px; angolo mediana {np.nanmedian(np.abs(A("ecc_ang")-A("odo_ang"))[ok]):.2f} deg')
print(f'  |phase-ECC| mediana {np.median(np.linalg.norm(e_pe[ok],axis=1)):.1f} px, quota entro 2 px {np.mean(np.linalg.norm(e_pe[ok],axis=1)<2)*100:.0f}%  | |phase-odom| entro 3 px {np.mean(np.linalg.norm(e_p,axis=1)<3)*100:.0f}%')
st = ok & (np.abs(A('dth')) < 1.0)
dv = np.abs(A('ecc')[st, 1]); print(f'  tratti dritti n={st.sum()}: scala longitudinale da ECC/odom = {np.median(dv/A("ds")[st]):.1f} px/m (IQR {np.percentile(dv/A("ds")[st],25):.1f}-{np.percentile(dv/A("ds")[st],75):.1f})')
fx = np.array([r['fix'] for r in out if r['fix'] and r['ecc_cc'] > 0.6])
if len(fx): print(f'  centro di rotazione (curve, n={len(fx)}): v mediana {np.median(fx[:,1]):.0f} px (IQR {np.percentile(fx[:,1],25):.0f}..{np.percentile(fx[:,1],75):.0f})')
