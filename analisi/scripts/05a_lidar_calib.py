"""Passo 5a: verso di rotazione delle scansioni (ICP in curva vs IMU) e ritardo LiDAR rispetto all'encoder."""
import sys, numpy as np
from scipy.spatial import cKDTree
cache = sys.argv[1]
def pts(D, k, mirror=1):
    r = D['scan_r'][k][:D['scan_n'][k]]; a = mirror*(D['scan_a0'][k] + D['scan_da'][k]*np.arange(len(r)))
    ok = np.isfinite(r) & (r > 0.25) & (r < 6); return np.c_[r[ok]*np.cos(a[ok]), r[ok]*np.sin(a[ok])]
def icp_rot(A, B, it=40):
    R = np.eye(2); t = np.zeros(2); tree = cKDTree(A)
    for _ in range(it):
        Bt = B@R.T+t; d, i = tree.query(Bt); m = d < max(0.05, np.percentile(d, 70)); P, Q = Bt[m], A[i[m]]
        mp, mq = P.mean(0), Q.mean(0); U, _, Vt = np.linalg.svd((P-mp).T@(Q-mq)); dR = (U@Vt).T
        if np.linalg.det(dR) < 0: dR[:,1] *= -1
        R = dR@R; t = dR@t+mq-dR@mp
    return np.degrees(np.arctan2(R[1,0], R[0,0])), np.median(d[m])
for run in sys.argv[2:]:
    D = np.load(f'{cache}/{run}.npz'); st = D['scan_t']; im = D['imu']; o = D['odo']
    yaw = np.interp(st, o[:,0], np.unwrap(o[:,3]))
    r = []
    for k in range(0, len(st)-13, 3):
        j = k+12; dy = np.degrees(yaw[j]-yaw[k])
        if abs(dy) > 4:
            a, res = icp_rot(pts(D, k), pts(D, j))
            if res < 0.05: r.append((dy, a))
    r = np.array(r)
    # ICP restituisce la rotazione che porta la scansione j su k: per un giro a sinistra (dy>0) ci si aspetta +dy
    print(f'{run}: coppie in curva {len(r)}, rapporto rot_ICP/rot_IMU mediano {np.median(r[:,1]/r[:,0]):+.2f}  (+1 = scansione CCW come ROS, -1 = specchiata)')
    # ritardo: velocita' radiale settore frontale vs encoder
    def front(k):
        rr = D['scan_r'][k][:D['scan_n'][k]]; a = np.degrees(D['scan_a0'][k]+D['scan_da'][k]*np.arange(len(rr))); d = (a+180) % 360-180
        m = (np.abs(d) < 4) & np.isfinite(rr) & (rr > 0.2) & (rr < 5.5); return np.median(rr[m]) if m.sum() > 1 else np.nan
    fr = np.array([front(k) for k in range(len(st))]); vr = -np.gradient(fr, st)
    e = D['enc']; best = None
    for lag in np.arange(-0.3, 1.0, 0.02):
        ve = 0.53*np.interp(st-lag, e[:,0], e[:,1]); m = np.isfinite(vr) & (np.abs(vr) < 0.5)
        err = np.nanmedian(np.abs(vr[m]-ve[m]))
        if best is None or err < best[0]: best = (err, lag)
    print(f'   ritardo LiDAR rispetto all\'encoder: {best[1]:.2f} s')
