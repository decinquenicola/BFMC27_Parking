"""Residuo laterale (finestra centrata sull'asse) per classi di curvatura delle coppie a 3 cm, marcia avanti e indietro."""
import sys, numpy as np, cv2, math
sys.argv = ['x', sys.argv[1], 'nessuno'] + sys.argv[2:]; g = {'__name__': 'm'}; exec(open(__import__('os').path.join(__import__('os').path.dirname(__import__('os').path.abspath(__file__)),'allinea_bev.py')).read().split("if CMD == 'test':")[0], g)
W, Hh, R0, R1 = g['W'], g['H'], g['R0'], g['R1']; c0 = int(round(g['U0']))-90; c1 = c0+180; win = cv2.createHanningWindow((180, 128), cv2.CV_32F)
rows = []
for run in g['RUNS']:
    d = g['carica'](run); n = len(d['t'])
    for i in range(0, n):
        j = int(np.searchsorted(d['s'], d['s'][i]+0.03))
        if j >= n or d['t'][j]-d['t'][i] > 0.8 or abs(d['v'][i]) < 0.08 or np.sign(d['v'][i]) != np.sign(d['v'][j]): continue
        Ii, Ij = np.array(d['F'][i]), np.array(d['F'][j]); gi, gj, vi, vj = g['grigio'](Ii), g['grigio'](Ij), g['valido'](Ii), g['valido'](Ij)
        Wo = g['warp_odom'](d, i, j); ai = cv2.warpAffine(gi, Wo, (W, Hh)); av = cv2.warpAffine(vi, Wo, (W, Hh), flags=cv2.INTER_NEAREST)
        m = (av & vj)[R0:R1, c0:c1].astype(bool)
        if m.mean() < 0.5: continue
        A = ai[R0:R1, c0:c1].copy(); B = gj[R0:R1, c0:c1].copy(); A[~m] = A[m].mean(); B[~m] = B[m].mean()
        (dx, dy), r = cv2.phaseCorrelate(A, B, win)
        if r < 0.45 or math.hypot(dx, dy) > 10: continue
        q0 = g['pix2veh'](np.array([[g['U0'], (R0+R1)/2]])); q1 = g['pix2veh'](np.array([[g['U0']+dx, (R0+R1)/2+dy]]))
        rows.append((np.sign(d['v'][i]), (d['TH'][j]-d['TH'][i])/0.03, (q1-q0)[0, 1]/0.03*100))
R = np.array(rows); print(g['cfg']['nome'], g['RUNS'], 'coppie', len(R))
for sg, nome in [(1, 'avanti'), (-1, 'indietro')]:
    for lo, hi, lab in [(-99, -0.6, 'destra forte'), (-0.6, -0.15, 'destra'), (-0.15, 0.15, 'dritto'), (0.15, 0.6, 'sinistra'), (0.6, 99, 'sinistra forte')]:
        m = (R[:, 0] == sg) & (R[:, 1] >= lo) & (R[:, 1] < hi)
        if m.sum() >= 8: print(f'  {nome:8s} {lab:15s} (curvatura {np.median(R[m,1]):+.2f} 1/m): n={m.sum():4d}, residuo laterale {np.mean(R[m,2]):+.2f} cm/m (err. std {np.std(R[m,2])/math.sqrt(m.sum()):.2f})')
    m = R[:, 0] == sg
    if m.sum() > 10:
        c = np.polyfit(R[m, 1], R[m, 2], 1); print(f'  {nome}: regressione residuo = {c[1]:+.2f} cm/m {c[0]:+.2f} cm/m per (1/m) di curvatura')
