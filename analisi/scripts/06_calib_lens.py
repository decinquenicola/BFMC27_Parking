"""Calibrazione lente da scacchiera 9x6 angoli interni, lato 25 mm. Modelli: standard, razionale, fisheye.
Uso: python3 06_calib_lens.py <cartella_immagini> <cartella_output>"""
import sys, glob, os, json, numpy as np, cv2
src, out = sys.argv[1], sys.argv[2]; os.makedirs(out, exist_ok=True)
P = (9, 6); SQ = 25.0
obj = np.zeros((P[0]*P[1], 3), np.float32); obj[:, :2] = np.mgrid[0:P[0], 0:P[1]].T.reshape(-1, 2)*SQ
EXCL = set(sys.argv[3].split(',')) if len(sys.argv) > 3 else set()
files = [f for d in src.split(',') for f in sorted(glob.glob(f'{d}/*.png')) if os.path.basename(d.rstrip('/'))+'/'+os.path.basename(f) not in EXCL]; O, I, names = [], [], []
crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 1e-4)
for f in files:
    img = cv2.imread(f); g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY); size = g.shape[::-1]
    ok, c = cv2.findChessboardCornersSB(g, P, cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
    if not ok:
        ok, c = cv2.findChessboardCorners(g, P, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
        if ok: c = cv2.cornerSubPix(g, c, (7, 7), (-1, -1), crit)
    if ok: O.append(obj); I.append(c.astype(np.float32)); names.append(os.path.basename(os.path.dirname(f))+'/'+os.path.basename(f))
    else: print('  angoli non trovati in', f.split('/')[-2]+'/'+os.path.basename(f))
print(f'immagini {len(files)}, usate {len(I)}, dimensione {size}')
allc = np.vstack([c.reshape(-1, 2) for c in I])
cov = np.zeros((size[1]//108+1, size[0]//128+1), int)
for x, y in allc: cov[int(y)//108, int(x)//128] += 1
print('copertura (celle 128x108 px con angoli):', (cov > 0).mean().round(2)); print(np.where(cov > 0, 1, 0))
res = {}
def per_view(K, D, rv, tv, fish=False):
    e = []
    for o, i, r, t in zip(O, I, rv, tv):
        p = cv2.fisheye.projectPoints(o.reshape(-1, 1, 3), r, t, K, D)[0] if fish else cv2.projectPoints(o, r, t, K, D)[0]
        e.append(np.sqrt(np.mean(np.sum((p.reshape(-1, 2)-i.reshape(-1, 2))**2, 1))))
    return np.array(e)
for name, flags in [('standard', 0), ('razionale', cv2.CALIB_RATIONAL_MODEL)]:
    rms, K, D, rv, tv = cv2.calibrateCamera(O, I, size, None, None, flags=flags)
    e = per_view(K, D, rv, tv); res[name] = dict(rms=rms, K=K, D=D, err=e, rv=rv, tv=tv)
try:
    Kf = np.zeros((3, 3)); Df = np.zeros((4, 1))
    rms, Kf, Df, rv, tv = cv2.fisheye.calibrate([o.reshape(-1, 1, 3).astype(np.float64) for o in O], [i.reshape(-1, 1, 2).astype(np.float64) for i in I], size, Kf, Df,
        flags=2 | 8, criteria=(3, 100, 1e-7))
    res['fisheye'] = dict(rms=rms, K=Kf, D=Df, err=per_view(Kf, Df, rv, tv, True), rv=rv, tv=tv)
except cv2.error as ex: print('fisheye fallito:', str(ex)[:120])
for k, r in res.items():
    K = r['K']; print(f"\n{k:9s} RMS {r['rms']:.3f} px | fx {K[0,0]:.1f} fy {K[1,1]:.1f} cx {K[0,2]:.1f} cy {K[1,2]:.1f} | D {np.round(r['D'].ravel(), 4).tolist()}")
    bad = [(n, round(float(x), 2)) for n, x in zip(names, r['err']) if x > 3*np.median(r['err'])]
    print(f"          errore per immagine: mediana {np.median(r['err']):.3f}, max {r['err'].max():.3f} | anomale: {bad}")
    hfov = 2*np.degrees(np.arctan(size[0]/2/K[0,0])); print(f'          FOV orizzontale (pinhole equivalente) ~{hfov:.0f} deg')
np.savez(f'{out}/calib_raw.npz', **{f'{k}_{q}': (v if not isinstance(v, tuple) else np.array(v)) for k, r in res.items() for q, v in r.items() if q in ('K', 'D', 'err')}, names=np.array(names), size=np.array(size))
json.dump(dict(names=names), open(f'{out}/usate.json', 'w'))

# mappa di copertura: tutti gli angoli su un frame
base = cv2.imread(files[0])//2
for c in I:
    for x, y in c.reshape(-1, 2): cv2.circle(base, (int(x), int(y)), 4, (0, 255, 255), -1)
cv2.imwrite(f'{out}/copertura_angoli.png', cv2.resize(base, None, fx=0.5, fy=0.5))
