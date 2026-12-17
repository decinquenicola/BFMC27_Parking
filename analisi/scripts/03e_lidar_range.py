"""Passo 3e: distanza percorsa vista dal LiDAR come variazione della distanza da una parete davanti/dietro, su tratti dritti."""
import sys, numpy as np
cache = sys.argv[1]
for run in sys.argv[2:]:
    D = np.load(f'{cache}/{run}.npz'); st = D['scan_t']; e = D['enc']
    s_enc = np.r_[0, np.cumsum(e[1:,1]*np.diff(e[:,0]))]       # distanza con segno
    S = np.interp(st, e[:,0], s_enc)
    def sector(k, c, w=4):
        r = D['scan_r'][k][:D['scan_n'][k]]; a = np.degrees(D['scan_a0'][k] + D['scan_da'][k]*np.arange(len(r)))
        d = (a - c + 180) % 360 - 180; m = (np.abs(d) < w) & np.isfinite(r) & (r > 0.2)
        return np.median(r[m]) if m.sum() >= 2 else np.nan
    for c in [0, 180]:
        rr = np.array([sector(k, c) for k in range(len(st))])
        # tratti dritti: finestre di 1.5 s con |wz| piccolo e |v|>0.1
        out = []
        for k in range(0, len(st)-15, 3):
            j = k+15; m = (e[:,0] > st[k]) & (e[:,0] < st[j])
            if m.sum() < 20 or np.abs(e[m,1]).min() < 0.1 or np.abs(e[m,2]).max() > 0.1 or np.ptp(np.sign(e[m,1])) > 0: continue
            if np.isnan(rr[k]) or np.isnan(rr[j]) or rr[k] > 5.5 or rr[j] > 5.5: continue
            out.append((S[j]-S[k], rr[j]-rr[k]))
        out = np.array(out)
        if len(out) > 3:
            ratio = -out[:,1]/out[:,0] if c == 0 else out[:,1]/out[:,0]
            print(f'{run} settore {c:3d} deg: n={len(out)}  d_enc mediana {np.median(np.abs(out[:,0])):.3f} m  d_lidar mediana {np.median(np.abs(out[:,1])):.3f} m  rapporto lidar/encoder {np.median(ratio):.2f} (IQR {np.percentile(ratio,25):.2f}..{np.percentile(ratio,75):.2f})')
        else: print(f'{run} settore {c}: troppo pochi tratti')
