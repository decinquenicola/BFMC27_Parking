"""Passo 2: scala della BEV dalle fughe delle piastrelle (passo atteso 11 cm e 21 cm)."""
import sys, numpy as np, cv2, json
sys.path.insert(0, __file__.rsplit('/',1)[0]); from common import *
def period(prof, lo, hi):
    p = prof - prof.mean(); n = 4096
    F = np.abs(np.fft.rfft(p * np.hanning(len(p)), n)); f = np.fft.rfftfreq(n)
    ok = (f > 1/hi) & (f < 1/lo); i = np.argmax(F * ok)
    a, b, c = F[i-1], F[i], F[i+1]; d = 0.5*(a-c)/(a-2*b+c)   # raffinamento parabolico
    fr = (i + d) / n
    return 1/fr, F[i] / (np.median(F[ok]) + 1e-9)
def profiles(th, v, ang):
    M = cv2.getRotationMatrix2D((W/2, H/2), ang, 1.0)
    t = cv2.warpAffine(th, M, (W, H)); vv = cv2.warpAffine(v.astype(np.float32), M, (W, H))
    return t, vv
def analyse(img):
    th, v = grout(img)
    best = None
    for a in np.arange(-25, 25.01, 0.5):
        t, vv = profiles(th, v, a)
        cs = t.sum(0) / (vv.sum(0) + 1); rs = t.sum(1) / (vv.sum(1) + 1)
        s = cs[vv.sum(0) > 40].var() + rs[vv.sum(1) > 80].var()
        if best is None or s > best[0]: best = (s, a)
    a = best[1]; t, vv = profiles(th, v, a)
    out = {'ang': a}
    # periodo lungo u (colonne) e v (righe), globale e per bande
    def colp(r0, r1):
        c = t[r0:r1].sum(0); n = vv[r0:r1].sum(0); ok = n > 0.6*(r1-r0)
        idx = np.where(ok)[0]; return (c[idx[0]:idx[-1]] / n[idx[0]:idx[-1]]) if len(idx) > 80 else None
    def rowp(c0, c1):
        c = t[:, c0:c1].sum(1); n = vv[:, c0:c1].sum(1); ok = n > 0.6*(c1-c0)
        idx = np.where(ok)[0]; return (c[idx[0]:idx[-1]] / n[idx[0]:idx[-1]]) if len(idx) > 60 else None
    for k, (r0, r1) in {'u_alto': (5, 60), 'u_basso': (60, 120), 'u_tutto': (5, 120)}.items():
        p = colp(r0, r1); out[k] = period(p, 18, 70) if p is not None else None
    for k, (c0, c1) in {'v_sx': (90, 150), 'v_centro': (134, 194), 'v_dx': (178, 238), 'v_tutto': (90, 238)}.items():
        p = rowp(c0, c1); out[k] = period(p, 18, 70) if p is not None else None
    return out
if __name__ == '__main__':
    res = []
    for run in sys.argv[2:]:
        F = np.load(f'{sys.argv[1]}/{run}_bev.npy', mmap_mode='r')
        for i in range(0, len(F), 15):
            o = analyse(np.array(F[i])); o['run'] = run; o['i'] = i; res.append(o)
    json.dump(res, open('/tmp/scale.json', 'w'), default=float)
    import collections
    for k in ['u_alto','u_basso','u_tutto','v_sx','v_centro','v_dx','v_tutto']:
        vals = np.array([r[k][0] for r in res if r[k] and r[k][1] > 4])
        if len(vals)==0: print(k,'nessuna stima'); continue
        h = np.histogram(vals, bins=np.arange(15, 72, 2))
        top = h[1][np.argsort(h[0])[::-1][:3]]
        print(f'{k:9s} n={len(vals):3d} mediana {np.median(vals):5.1f} px  mode bins {top}')
    print('angoli:', np.percentile([r['ang'] for r in res], [5, 50, 95]))
