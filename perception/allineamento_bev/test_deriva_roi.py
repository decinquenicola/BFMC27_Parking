"""Residuo laterale medio in marcia avanti (coppie a 3 cm) in funzione della posizione della finestra di phaseCorrelate.
In una vista dall'alto corretta non deve dipendere dalla finestra e deve essere ~0."""
import sys, numpy as np, cv2, math, csv
sys.argv = ['x', sys.argv[1], 'nessuno'] + sys.argv[2:]; g = {'__name__': 'm'}; exec(open(__import__('os').path.join(__import__('os').path.dirname(__import__('os').path.abspath(__file__)),'allinea_bev.py')).read().split("if CMD == 'test':")[0], g)
W, Hh, R0, R1 = g['W'], g['H'], g['R0'], g['R1']; righe = []
for run in g['RUNS']:
    d = g['carica'](run); n = len(d['t']); pairs = []
    for i in range(n):
        j = int(np.searchsorted(d['s'], d['s'][i]+0.03))
        if j < n and d['v'][i] > 0.1 and d['v'][j] > 0.1 and d['t'][j]-d['t'][i] < 0.6: pairs.append((i, j))
    pairs = pairs[::max(1, len(pairs)//110)]
    for c0 in range(0, W-180+1, 37):
        c1 = c0+180; win = cv2.createHanningWindow((180, 128), cv2.CV_32F); rx = []; ry = []
        for i, j in pairs:
            Ii, Ij = np.array(d['F'][i]), np.array(d['F'][j]); gi, gj, vi, vj = g['grigio'](Ii), g['grigio'](Ij), g['valido'](Ii), g['valido'](Ij)
            Wo = g['warp_odom'](d, i, j); ai = cv2.warpAffine(gi, Wo, (W, Hh)); av = cv2.warpAffine(vi, Wo, (W, Hh), flags=cv2.INTER_NEAREST)
            m = (av & vj)[R0:R1, c0:c1].astype(bool)
            if m.mean() < 0.5: continue
            A = ai[R0:R1, c0:c1].copy(); B = gj[R0:R1, c0:c1].copy(); A[~m] = A[m].mean(); B[~m] = B[m].mean()
            (dx, dy), r = cv2.phaseCorrelate(A, B, win)
            if r > 0.45 and math.hypot(dx, dy) < 10: rx.append(dx); ry.append(dy)
        if len(rx) < 15: continue
        # residuo laterale in metri per metro percorso (pendenza), usando la mappa pixel->auto
        q0 = g['pix2veh'](np.array([[c0+90, (R0+R1)/2]])); q1 = g['pix2veh'](np.array([[c0+90+np.mean(rx), (R0+R1)/2+np.mean(ry)]]))
        lat_cm_per_m = (q1-q0)[0, 1]/0.03*100
        righe.append(dict(bev=g['cfg']['nome'], run=run, colonna_centro=c0+90, coppie=len(rx), res_x_px=np.mean(rx), res_y_px=np.mean(ry), deriva_laterale_cm_per_m=lat_cm_per_m))
        print(f"{g['cfg']['nome']:14s} {run} finestra centro u={c0+90:3d} (asse auto u={g['U0']:.0f}): residuo laterale {np.mean(rx):+.3f} px/passo -> {lat_cm_per_m:+.2f} cm per metro percorso (n={len(rx)})", flush=True)
with open(f"{g['OUT']}/deriva_vs_finestra_{'_'.join(g['RUNS'])}.csv", 'w', newline='') as fh:
    w = csv.DictWriter(fh, list(righe[0].keys())); w.writeheader(); w.writerows(righe)
