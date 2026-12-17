"""Vincolo di non slittamento laterale dell'asse posteriore: per ogni coppia di frame, lo spostamento dei punti
dell'asse posteriore e' parallelo alla direzione di marcia. Stima congiunta: direzione di marcia (heading) e
coordinata longitudinale dell'asse posteriore, nella mappa a terra della camera (coordinate griglia run_on_01)."""
import sys, glob, json, numpy as np
out = sys.argv[1]; R_, X0, Y1 = 0.005, -0.9, 1.6
A = np.vstack([np.load(f) for f in sorted(glob.glob(out+'_moto_*.npy'))]); cc = A[:, 0]; W = A[:, 2:].reshape(-1, 2, 3)
ok = cc > 0.8; W = W[ok]
S = np.diag([R_, -R_]); o = np.array([X0, Y1]); Si = np.linalg.inv(S)
Am = np.array([S @ w[:, :2] @ Si for w in W]); bm = np.array([S @ w[:, 2] + o - S @ w[:, :2] @ Si @ o for w in W])
mov = np.linalg.norm(bm + np.einsum('kij,j->ki', Am, np.zeros(2)), axis=1) > 0
def solve(hd):
    th = np.radians(hd); n = np.array([-np.sin(th), np.cos(th)]); f = np.array([np.cos(th), np.sin(th)])
    # punto dell'asse posteriore c = x_r * f + y * n (y non osservabile): vincolo n.((I-A)c - b) = 0
    a = np.einsum('i,kij,j->k', n, np.eye(2)[None]-Am, f); rhs = np.einsum('i,ki->k', n, bm)
    # contributo della componente laterale (non osservabile) trascurato: n.(I-A)n ~ 0 per rotazioni piccole
    w = np.ones(len(a))
    for _ in range(10):
        x = np.sum(w*a*rhs)/np.sum(w*a*a); r = a*x - rhs; s = 1.4826*np.median(np.abs(r))+1e-9; w = 1/np.maximum(1, np.abs(r)/(2*s))
    return x, np.median(np.abs(r)), r
best = min(((h,)+solve(h)[:2] for h in np.arange(80, 110, 0.02)), key=lambda q: q[2])
hd, xr, med = best
# incertezza: bootstrap
rng = np.random.default_rng(0); bs = []
Am0, bm0 = Am.copy(), bm.copy()
for _ in range(60):
    idx = rng.integers(0, len(Am0), len(Am0)); Am, bm = Am0[idx], bm0[idx]
    bs.append(min(((h,)+solve(h)[:2] for h in np.arange(hd-3, hd+3, 0.05)), key=lambda q: q[2])[:2])
Am, bm = Am0, bm0; bs = np.array(bs)
print(f'coppie usate {len(Am)} | direzione di marcia {hd:.2f} deg (bootstrap 5-95%: {np.percentile(bs[:,0],5):.2f}..{np.percentile(bs[:,0],95):.2f})')
print(f'asse posteriore: coordinata longitudinale {xr:.3f} m (bootstrap 5-95%: {np.percentile(bs[:,1],5):.3f}..{np.percentile(bs[:,1],95):.3f}) | residuo mediano {med*1000:.2f} mm')
d = json.load(open(out+'_estrinseci_moto.json')); d.update(heading_deg_nh=float(hd), rear_axle_lon_nh=float(xr), heading_ci=[float(np.percentile(bs[:,0],5)), float(np.percentile(bs[:,0],95))], rear_ci=[float(np.percentile(bs[:,1],5)), float(np.percentile(bs[:,1],95))])
json.dump(d, open(out+'_estrinseci_moto.json', 'w'), indent=1)
