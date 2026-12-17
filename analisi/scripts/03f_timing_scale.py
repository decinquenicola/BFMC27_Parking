"""Passo 3f (encoder ritenuto corretto): stima insieme ritardo camera e scala longitudinale BEV
confrontando lo spostamento dell'immagine (phaseCorrelate, banda centrale) con l'encoder."""
import sys, os, numpy as np, cv2
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
cache, out = sys.argv[1], sys.argv[2]
for run in sys.argv[3:]:
    D = np.load(f'{cache}/{run}.npz'); F = np.load(f'{cache}/{run}_bev.npy', mmap_mode='r'); bt = D['bev_t']; e = D['enc']
    r0, r1, c0, c1 = 15, 135, 110, 250; win = cv2.createHanningWindow((c1-c0, r1-r0), cv2.CV_32F)
    g = [cv2.cvtColor(np.array(F[k][r0:r1, c0:c1]), cv2.COLOR_BGR2GRAY).astype(np.float32) for k in range(len(bt))]
    res = [cv2.phaseCorrelate(g[k], g[k+1], win) for k in range(len(bt)-1)]
    dv = np.array([x[0][1] for x in res]); rs = np.array([x[1] for x in res]); tm = 0.5*(bt[1:]+bt[:-1]); dt = np.diff(bt)
    best = None
    for lag in np.arange(-0.2, 1.2, 0.01):
        ve = np.interp(tm-lag, e[:,0], e[:,1])*dt; m = (np.abs(ve) > 0.002) & (rs > 0.1)
        S = np.median(dv[m]/ve[m]); err = np.median(np.abs(dv[m]-S*ve[m]))
        if best is None or err < best[0]: best = (err, lag, S, m.sum())
    err, lag, S, n = best
    ve = np.interp(tm-lag, e[:,0], e[:,1])*dt; m = (np.abs(ve) > 0.002) & (rs > 0.1); q = np.percentile(dv[m]/ve[m], [25, 75])
    print(f'{run}: ritardo camera {lag:.2f} s | scala longitudinale (banda centrale) {S:.1f} px/m (IQR {q[0]:.0f}-{q[1]:.0f}) | segno: avanti = {"+v immagine" if S>0 else "-v immagine"} | n={n}')
    fig, ax = plt.subplots(figsize=(12, 3.5)); t0 = bt[0]
    ax.plot(tm-t0, np.interp(tm-lag, e[:,0], e[:,1]), label=f'encoder ritardato {lag:.2f} s'); ax.plot(tm-t0, dv/dt/S, '.', ms=2, label=f'immagine / {S:.0f} px/m')
    ax.grid(); ax.legend(); ax.set_xlabel('t [s]'); ax.set_ylabel('m/s'); ax.set_title(run); fig.tight_layout(); fig.savefig(f'{out}/timing_{run}.png', dpi=75); plt.close(fig)
