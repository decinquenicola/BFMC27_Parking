"""Passo 3c: velocita' apparente nell'immagine (phaseCorrelate fra frame consecutivi) contro velocita' encoder.
Serve a scoprire ritardi o code nella pipeline camera."""
import sys, os, numpy as np, cv2
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); from common import *
cache, run, out = sys.argv[1], sys.argv[2], sys.argv[3]; S = 217.0
D = np.load(f'{cache}/{run}.npz'); F = np.load(f'{cache}/{run}_bev.npy', mmap_mode='r'); bt = D['bev_t']; e = D['enc']; mc = D['mc']
r0, r1, c0, c1 = 15, 135, 120, 280; win = cv2.createHanningWindow((c1-c0, r1-r0), cv2.CV_32F)
g = [cv2.cvtColor(np.array(F[k][r0:r1, c0:c1]), cv2.COLOR_BGR2GRAY).astype(np.float32) for k in range(len(bt))]
dv = np.array([cv2.phaseCorrelate(g[k], g[k+1], win)[0][1] for k in range(len(bt)-1)])
tm = 0.5*(bt[1:]+bt[:-1]); vimg = dv/np.diff(bt)/S
t0 = bt[0]; venc = np.interp(tm, e[:,0], e[:,1]); vcmd = np.interp(tm, mc[:,0], mc[:,1])
# miglior ritardo e fattore di scala temporale
best = None
for lag in np.arange(-0.5, 3.0, 0.02):
    for k in np.arange(0.3, 1.21, 0.02):
        ve = np.interp(t0 + (tm-t0)*k - lag, e[:,0], e[:,1]) * 1.0
        err = np.mean((np.abs(vimg) - np.abs(ve))**2)
        if best is None or err < best[0]: best = (err, lag, k)
_, lag, k = best
print(f'{run}: distanza da immagine {np.sum(np.abs(dv))/S:.2f} m (S={S}) vs encoder {np.sum(np.abs(np.diff(e[:,0]))*np.abs(e[1:,1])):.2f} m')
print(f'  miglior modello: immagine(t) = encoder(t0 + {k:.2f}*(t-t0) - {lag:.2f}s)  -> tempo immagine scorre a {k:.2f}x, ritardo iniziale {lag:.2f}s')
fig, ax = plt.subplots(2, 1, figsize=(12, 6), sharex=True)
ax[0].plot(tm-t0, np.abs(venc), label='|v| encoder'); ax[0].plot(tm-t0, np.abs(vimg), '.', ms=2, label='|v| da immagine (S=217 px/m)'); ax[0].plot(tm-t0, np.abs(vcmd), '--', label='|v| comando'); ax[0].legend(); ax[0].set_ylabel('m/s'); ax[0].grid()
ax[1].plot(tm-t0, np.abs(np.interp(t0+(tm-t0)*k-lag, e[:,0], e[:,1])), label=f'encoder ritardato/stirato (k={k:.2f}, lag={lag:.2f}s)'); ax[1].plot(tm-t0, np.abs(vimg), '.', ms=2, label='immagine'); ax[1].legend(); ax[1].grid(); ax[1].set_xlabel('t bag [s]')
fig.tight_layout(); fig.savefig(f'{out}/timing_{run}.png', dpi=80)
np.save(f'{cache}/vimg_{run}.npy', np.c_[tm, dv])
