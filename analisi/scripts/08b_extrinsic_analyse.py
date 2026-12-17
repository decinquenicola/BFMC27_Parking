import sys, glob, json, numpy as np
out = sys.argv[1]; R_, X0, Y1 = 0.005, -0.9, 1.6
A = np.vstack([np.load(f) for f in sorted(glob.glob(out+'_moto_*.npy'))]); print('coppie totali', len(A), 'file', glob.glob(out+'_moto_*.npy'))
cc, ang, W = A[:, 0], A[:, 1], A[:, 2:].reshape(-1, 2, 3); ok = cc > 0.75
t = W[:, :, 2]; mag = np.linalg.norm(t, axis=1)
for thr in [0.1, 0.2, 0.3]:
    st = ok & (np.abs(ang) < thr) & (mag > 3.0) & (mag < 20)
    d = np.c_[t[st, 0], -t[st, 1]]; dirn = np.degrees(np.arctan2(d[:, 1], d[:, 0])) % 180
    print(f'soglia |dpsi|<{thr} deg: dritti {st.sum()}, asse marcia {np.median(dirn):.2f} deg (IQR {np.percentile(dirn,25):.2f}-{np.percentile(dirn,75):.2f}), media pesata {np.degrees(np.arctan2(*(np.sum(np.c_[np.sin(2*np.radians(dirn)), np.cos(2*np.radians(dirn))]*mag[st,None],0))))/2 % 180:.2f}')
st = ok & (np.abs(ang) < 0.2) & (mag > 3.0) & (mag < 20); d = np.c_[t[st, 0], -t[st, 1]]; head = np.median(np.degrees(np.arctan2(d[:, 1], d[:, 0])) % 180)
th = np.radians(head); fwd = np.array([np.cos(th), np.sin(th)]); lat = np.array([-np.sin(th), np.cos(th)])
cu = []
for i in np.where(ok & (np.abs(ang) > 1.0))[0]:
    c = np.linalg.solve(np.eye(2) - W[i, :, :2], W[i, :, 2]); cu.append((X0 + c[0]*R_, Y1 - c[1]*R_, ang[i]))
cu = np.array(cu); lon = cu[:, :2] @ fwd; la = cu[:, :2] @ lat
print(f'curve |dpsi|>1 deg: {len(cu)} | longitudinale centro rotazione mediana {np.median(lon):.3f} m (IQR {np.percentile(lon,25):.3f}..{np.percentile(lon,75):.3f})')
res = dict(heading_deg=float(head), rear_axle_lon_grid=float(np.median(lon)))
for s in [1, -1]:
    m = np.sign(cu[:, 2]) == s
    print(f'  {"antioraria (sinistra)" if s>0 else "oraria (destra)"}: n={m.sum()}, laterale {np.median(la[m]):+.3f} (IQR {np.percentile(la[m],25):+.3f}..{np.percentile(la[m],75):+.3f}), longitudinale {np.median(lon[m]):.3f}')
    res['lat_'+('sx' if s > 0 else 'dx')] = float(np.median(la[m]))
res['centerline_lat_grid'] = 0.5*(res['lat_sx']+res['lat_dx']); print('asse auto (media sx/dx) laterale:', round(res['centerline_lat_grid'], 3), 'm')
json.dump(res, open(out+'_estrinseci_moto.json', 'w'), indent=1)
