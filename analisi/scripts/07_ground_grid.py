"""Omografia immagine (raddrizzata) -> pavimento, dalle fughe delle piastrelle (passo 11 cm lungo marcia, 21 cm trasversale).
Uso: python3 07_ground_grid.py <intrinseci.yaml> <immagine.png> <out_prefix>"""
import sys, numpy as np, cv2, yaml
cy = yaml.safe_load(open(sys.argv[1])); K = np.array(cy['camera_matrix']['data']).reshape(3, 3); D = np.array(cy['distortion_coefficients']['data'])
img = cv2.imread(sys.argv[2]); out = sys.argv[3]; H_, W_ = img.shape[:2]
u = cv2.undistort(img, K, D, None, K); g = cv2.cvtColor(u, cv2.COLOR_BGR2GRAY)
hsv = cv2.cvtColor(u, cv2.COLOR_BGR2HSV); blue = cv2.inRange(hsv, (95, 80, 40), (130, 255, 255)) > 0
# zona pavimento: sotto y=300, esclusi cofano e LiDAR
roi = np.zeros(g.shape, np.uint8); roi[300:, :] = 1
cv2.fillPoly(roi, [np.int32([[250, 1296], [560, 1020], [1650, 1005], [1980, 1296]])], 0)
th = cv2.morphologyEx(g, cv2.MORPH_TOPHAT, cv2.getStructuringElement(cv2.MORPH_RECT, (31, 31)))
m = ((th > np.percentile(th[roi > 0], 88)) & (roi > 0) & ~cv2.dilate(blue.astype(np.uint8), np.ones((15, 15), np.uint8)).astype(bool)).astype(np.uint8)
m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
L = cv2.HoughLines(m*255, 2, np.pi/720, 260)
L = L.reshape(-1, 2)[:400] if L is not None else np.zeros((0, 2))
# raggruppa candidati vicini (stessa retta): |drho|<14 px e |dtheta|<1.5 deg
keep = []
for rho, t in L:
    if all(not (abs(rho-r2) < 14 and abs(t-t2) < np.radians(1.5)) for r2, t2 in keep): keep.append((rho, t))
ys, xs = np.nonzero(m); P_all = np.c_[xs, ys].astype(np.float32); del ys, xs
lines = []
for rho, t in keep:
    d = P_all[:, 0]*np.cos(t) + P_all[:, 1]*np.sin(t) - rho; sel = np.abs(d) < 8
    if sel.sum() < 150: continue
    P = P_all[sel].astype(float); c = P.mean(0); _, _, vt = np.linalg.svd(P-c, full_matrices=False); dv = vt[0]; nn = np.array([-dv[1], dv[0]])
    l = np.r_[nn, -nn@c]; ang = np.degrees(np.arctan2(dv[1], dv[0])) % 180
    lines.append((l, ang, int(sel.sum())))
print('candidati hough', len(L), 'dopo raggruppamento', len(keep))
trans = [l for l, a, n in lines if min(a, 180-a) < 25]; longi = [l for l, a, n in lines if min(a, 180-a) >= 25]
print(f'rette: {len(lines)} (trasversali {len(trans)}, longitudinali {len(longi)})')
def vp(ls):
    A = np.array([l/np.linalg.norm(l[:2]) for l in ls]); _, _, vt = np.linalg.svd(A); return vt[-1]
v1, v2 = vp(longi), vp(trans); hor = np.cross(v1, v2); hor = hor/hor[2]
Hp = np.array([[1, 0, 0], [0, 1, 0], hor])
def tl(l, Hm): return np.linalg.inv(Hm).T @ l
def ang_of(l): return np.arctan2(-l[0], l[1])
a1 = np.median([ang_of(tl(l, Hp)) % np.pi for l in longi]); R = cv2.getRotationMatrix2D((0, 0), np.degrees(a1)-90, 1); R = np.vstack([R, [0, 0, 1]])
H1 = R @ Hp
a2 = np.median([((ang_of(tl(l, H1)) + np.pi/2) % np.pi) - np.pi/2 for l in trans])   # trasversali -> orizzontali con taglio
S = np.array([[1, 0, 0], [np.tan(-a2), 1, 0], [0, 0, 1]]); H2 = S @ H1
def pos(ls, axis):   # posizione delle rette parallele: x per verticali, y per orizzontali
    out_ = []
    for l in ls:
        q = tl(l, H2); q = q/np.linalg.norm(q[:2]); out_.append(-q[2]/q[axis] if abs(q[axis]) > 0.9 else np.nan)
    return np.array(out_)
px, py = pos(longi, 0), pos(trans, 1)
def index(p):
    p = np.sort(p[np.isfinite(p)]); d = np.diff(p); s = np.median(d[d > 0.5*np.median(d)])
    for _ in range(5):
        k = np.round((p-p[0])/s); s = np.polyfit(k, p, 1)[0]
    return s
sx, sy = index(px), index(py)
A = np.diag([0.21/sx, 0.11/sy, 1.0]) @ H2      # immagine -> metri (assi della griglia, origine arbitraria)
# corrispondenze: intersezioni delle rette con indici interi
def lab(p, s): return np.round((p - np.nanmin(p))/s)
kx, ky = lab(px, sx), lab(py, sy); I, G = [], []
for la, ka in zip(longi, kx):
    for lb, kb in zip(trans, ky):
        if not (np.isfinite(ka) and np.isfinite(kb)): continue
        p = np.cross(la, lb); p = p[:2]/p[2]
        if 0 <= p[0] < W_ and 300 <= p[1] < H_ and roi[int(p[1]), int(p[0])]: I.append(p); G.append((ka*0.21, kb*0.11))
I, G = np.float32(I), np.float32(G)
Hf, inl = cv2.findHomography(I, G, cv2.RANSAC, 0.01)
r = cv2.perspectiveTransform(I.reshape(-1, 1, 2), Hf).reshape(-1, 2) - G; e = np.linalg.norm(r, axis=1)[inl.ravel() > 0]*1000
print(f'incroci {len(I)}, inlier {int(inl.sum())}; residuo sul pavimento: mediana {np.median(e):.1f} mm, p90 {np.percentile(e, 90):.1f} mm, max {e.max():.1f} mm')
# immagine raddrizzata a 2 mm/px su 2.0 x 1.6 m per controllo
Gc = cv2.perspectiveTransform(np.float32([[[W_/2, 1000]]]), Hf)[0, 0]
res = 0.002; T = np.array([[1/res, 0, 0.8/res - Gc[0]/res], [0, -1/res, 0], [0, 0, 1]])
far = cv2.perspectiveTransform(np.float32([[[W_/2, 320]]]), Hf)[0, 0]; T[1, 2] = (far[1])/res
bev = cv2.warpPerspective(u, T @ Hf, (int(1.6/res), int(abs(far[1]-Gc[1])/res)+60))
cv2.imwrite(out+'_rettificata.png', bev)
vis = u.copy()
for p in I: cv2.circle(vis, tuple(int(x) for x in p), 6, (0, 255, 255), -1)
cv2.imwrite(out+'_incroci.png', cv2.resize(vis, None, fx=0.4, fy=0.4))
np.save(out+'_H.npy', Hf); np.save(out+'_corr.npy', np.c_[I, G])
