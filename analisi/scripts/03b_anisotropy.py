"""Passo 3b: autocalibrazione dell'anisotropia della BEV dalle curve.
Una rotazione rigida a terra, vista in una BEV con scale sx (u) e sy (v), diventa A = S R S^-1:
a01 = -sin(th)*sx/sy, a10 = sin(th)*sy/sx  ->  sx/sy = sqrt(-a01/a10), sin(th) = sqrt(-a01*a10)."""
import sys, os, math, numpy as np, cv2
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); from common import *
cache = sys.argv[1]; res = []
for run in sys.argv[2:]:
    D = np.load(f'{cache}/{run}.npz'); F = np.load(f'{cache}/{run}_bev.npy', mmap_mode='r'); bt = D['bev_t']; o = D['odo']
    TH = np.interp(bt, o[:,0], np.unwrap(o[:,3]))
    for i in range(0, len(bt)-1, 3):
        j = i + 1
        while j < len(bt) and abs(TH[j]-TH[i]) < math.radians(7) and bt[j]-bt[i] < 2.0: j += 1
        if j >= len(bt) or abs(TH[j]-TH[i]) < math.radians(7): continue
        gi = cv2.cvtColor(np.array(F[i]), cv2.COLOR_BGR2GRAY).astype(np.float32); gj = cv2.cvtColor(np.array(F[j]), cv2.COLOR_BGR2GRAY).astype(np.float32)
        best = None
        for init_shift in [(0, 0)]:
            Wi = np.float32([[1,0,0],[0,1,0]])
            try:
                cc, Wa = cv2.findTransformECC(gi, gj, Wi, cv2.MOTION_AFFINE, (3, 200, 1e-6), valid_mask(np.array(F[i]), 11).astype(np.uint8), 5)
            except cv2.error: continue
            best = (cc, Wa)
        if best is None or best[0] < 0.7: continue
        Wa = best[1]; a01, a10 = Wa[0,1], Wa[1,0]
        if a01*a10 >= 0: continue
        res.append((run, i, j, math.degrees(TH[j]-TH[i]), best[0], math.sqrt(-a01/a10), math.degrees(math.asin(min(1, math.sqrt(-a01*a10))))*np.sign(a10)))
r = np.array([x[3:] for x in res], float)
print('coppie in curva valide:', len(r))
for x in res[:12]: print('  %s %4d-%4d  dth_odom %6.1f  cc %.2f  sx/sy %.2f  dth_img(se isotropo) %6.1f' % x)
if len(r): print(f'sx/sy mediana {np.median(r[:,2]):.2f} (IQR {np.percentile(r[:,2],25):.2f}-{np.percentile(r[:,2],75):.2f})')
