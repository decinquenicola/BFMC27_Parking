"""Nuova BEV metrica: tabella di rimappatura (immagine distorta 2304x1296 -> BEV) + omografia equivalente.
Convenzione BEV come l'attuale: in alto = avanti, colonna centrale = asse auto, bordo basso a X_BOTTOM dall'asse posteriore."""
import sys, json, numpy as np, cv2, yaml
cy = yaml.safe_load(open(sys.argv[1])); K = np.array(cy['camera_matrix']['data']).reshape(3, 3); D = np.array(cy['distortion_coefficients']['data'])
H = np.load(sys.argv[2]); E = json.load(open(sys.argv[3])); out = sys.argv[4]
WO, HO, MPP, X_BOTTOM = 328, 153, 0.004261354192311847, 0.45
th = np.radians(E['heading_deg_nh']); f = np.array([np.cos(th), np.sin(th)]); n = np.array([-np.sin(th), np.cos(th)])
c_r = E['rear_axle_lon_nh']*f + E['centerline_lat_grid']*n          # asse posteriore (centro) in coordinate griglia
jj, ii = np.mgrid[0:HO, 0:WO].astype(np.float64)
x = X_BOTTOM + (HO - jj - 0.5)*MPP; y = (WO/2 - ii - 0.5)*MPP          # coordinate auto: x avanti, y sinistra
G = c_r[None, None, :] + x[..., None]*f + y[..., None]*n
Hi = np.linalg.inv(H); P = np.c_[G.reshape(-1, 2), np.ones(HO*WO)] @ Hi.T; P = P[:, :2]/P[:, 2:]   # immagine raddrizzata
nrm = (np.c_[P, np.ones(len(P))] @ np.linalg.inv(K).T)
dist = cv2.projectPoints(nrm.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), K, D)[0].reshape(-1, 2)        # immagine originale
back = cv2.undistortPoints(dist.reshape(-1, 1, 2), K, D, P=K).reshape(-1, 2)        # verifica andata/ritorno
bad = (np.linalg.norm(back - P, axis=1) > 0.5) | (dist[:, 0] < 0) | (dist[:, 0] > 2303) | (dist[:, 1] < 0) | (dist[:, 1] > 1295) | (P[:, 1] < 330)
dist[bad] = -1
print(f'pixel BEV non affidabili o fuori immagine: {bad.mean()*100:.0f}%')
mapx = dist[:, 0].reshape(HO, WO).astype(np.float32); mapy = dist[:, 1].reshape(HO, WO).astype(np.float32)
fs = cv2.FileStorage(out+'_bev_maps.yaml', cv2.FILE_STORAGE_WRITE); fs.write('map_x', mapx); fs.write('map_y', mapy)
fs.write('meter_pixel_ratio', MPP); fs.write('bev_bottom_from_rear_axle_m', X_BOTTOM); fs.release()
# omografia equivalente (per chi vuole tenere warpPerspective): fit su tutti i pixel, residuo
src = dist.astype(np.float32); dst = np.c_[ii.ravel(), jj.ravel()].astype(np.float32)
inside = src[:, 0] >= 0
Hb, _ = cv2.findHomography(src[inside], dst[inside], 0); pr = cv2.perspectiveTransform(src[inside].reshape(-1, 1, 2), Hb).reshape(-1, 2)
e = np.linalg.norm(pr - dst[inside], axis=1)
print(f'omografia equivalente: errore mediana {np.median(e):.2f} px, p95 {np.percentile(e,95):.2f}, max {e.max():.2f} px (1 px = {MPP*1000:.1f} mm)')
json.dump(dict(bev_matrix=(Hb/Hb[2, 2]).ravel().tolist(), bev_output_width=WO, bev_output_height=HO, meter_pixel_ratio=MPP,
               bev_bottom_from_rear_axle_m=X_BOTTOM, errore_omografia_px=dict(mediana=float(np.median(e)), p95=float(np.percentile(e, 95)), max=float(e.max()))),
          open(out+'_bev_param.json', 'w'), indent=1)
np.save(out+'_mapx.npy', mapx); np.save(out+'_mapy.npy', mapy)
