"""Ripetibilita' di due omografie della stessa camera (auto in posizioni diverse): differenza dopo allineamento rigido."""
import sys, numpy as np
H1, H3 = np.load(sys.argv[1]), np.load(sys.argv[2])
xs, ys = np.meshgrid(np.linspace(150, 2150, 15), np.linspace(420, 1000, 10)); P = np.c_[xs.ravel(), ys.ravel()]
P = P[~((P[:, 1] > 990) & (P[:, 0] > 560) & (P[:, 0] < 1650))]
tf = lambda H, p: (lambda q: q[:, :2]/q[:, 2:])(np.c_[p, np.ones(len(p))] @ H.T)
A, B = tf(H1, P), tf(H3, P); ma, mb = A.mean(0), B.mean(0)
U, _, Vt = np.linalg.svd((B-mb).T @ (A-ma)); R = (U @ Vt).T
if np.linalg.det(R) < 0: Vt[-1] *= -1; R = (U @ Vt).T
e = np.linalg.norm((B-mb) @ R.T + ma - A, axis=1)*1000; r = np.linalg.norm(A - A.mean(0), axis=1)
print('ripetibilita: mediana %.1f mm, p90 %.1f mm, max %.1f mm (%d punti, area %.2f x %.2f m)' % (np.median(e), np.percentile(e, 90), e.max(), len(P), np.ptp(A[:, 0]), np.ptp(A[:, 1])))
near = A[:, 1] < np.percentile(A[:, 1], 60); print('  60%% piu vicino: mediana %.1f mm, p90 %.1f | resto: mediana %.1f mm' % (np.median(e[near]), np.percentile(e[near], 90), np.median(e[~near])))
