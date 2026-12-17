"""Passo 3d: terzo arbitro. ICP fra scansioni LiDAR (metriche per costruzione) contro encoder."""
import sys, numpy as np
from scipy.spatial import cKDTree
cache = sys.argv[1]
def pts(D, k):
    r = D['scan_r'][k][:D['scan_n'][k]]; a = D['scan_a0'][k] + D['scan_da'][k]*np.arange(len(r))
    ok = np.isfinite(r) & (r > 0.15) & (r < 6); return np.c_[r[ok]*np.cos(a[ok]), r[ok]*np.sin(a[ok])]
def icp(A, B, it=40):   # trova R,t con R@B+t ~ A
    R = np.eye(2); t = np.zeros(2); tree = cKDTree(A)
    for _ in range(it):
        Bt = B@R.T + t; d, i = tree.query(Bt); m = d < max(0.05, np.percentile(d, 70))
        P, Q = Bt[m], A[i[m]]; mp, mq = P.mean(0), Q.mean(0)
        U, _, Vt = np.linalg.svd((P-mp).T@(Q-mq)); dR = (U@Vt).T
        if np.linalg.det(dR) < 0: dR[:, 1] *= -1
        R = dR@R; t = dR@t + mq - dR@mp
    return R, t, np.median(d[m])
for run in sys.argv[2:]:
    D = np.load(f'{cache}/{run}.npz'); st = D['scan_t']; e = D['enc']
    res = []
    for k in range(0, len(st)-12, 4):
        j = k+10   # ~1 s
        m = (e[:,0] > st[k]) & (e[:,0] < st[j])
        if m.sum() < 20: continue
        v = e[m,1]; wz = e[m,2]
        if np.abs(v).min() < 0.1 or np.abs(wz).max() > 0.15 or np.ptp(np.sign(v)) > 0: continue
        d_enc = np.trapz(np.abs(v), e[m,0])
        R, t, r = icp(pts(D, k), pts(D, j))
        if r < 0.03: res.append((d_enc, np.hypot(*t), np.degrees(np.arctan2(R[1,0], R[0,0]))))
    res = np.array(res)
    print(f'{run}: coppie {len(res)} | distanza encoder mediana {np.median(res[:,0]):.3f} m | ICP lidar mediana {np.median(res[:,1]):.3f} m | rapporto lidar/encoder {np.median(res[:,1]/res[:,0]):.2f} (IQR {np.percentile(res[:,1]/res[:,0],25):.2f}-{np.percentile(res[:,1]/res[:,0],75):.2f})')
