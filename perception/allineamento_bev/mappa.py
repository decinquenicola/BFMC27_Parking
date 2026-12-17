"""Mappa del pavimento (mosaico BEV metrico) dalle pose della catena camera (IMU + phaseCorrelate + ECC traslazione).
Uso: python3 mappa.py <config> <cartella_risultati_catena> [run ...]
Usa tutta la parte valida della BEV, con peso maggiore alle righe vicine all'auto (piu' nitide)."""
import sys, os, csv, math, numpy as np, cv2
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
sys.argv = [sys.argv[0], sys.argv[1], 'nessuno'] + sys.argv[2:]
g = {'__name__': 'm', '__file__': os.path.abspath('allinea_bev.py')}; exec(open('allinea_bev.py').read().split("if CMD == 'test':")[0], g)
RISU = g['RUNS'][0]; RUNS = g['RUNS'][1:] or ['run_on_01', 'run_on_02', 'run_on_03']; RES = 0.004
W, H, MA = g['W'], g['H'], g['MA']
wrow = np.linspace(0.3, 1.0, H)[:, None]*np.ones((1, W))            # peso: righe in basso (vicine) piu' affidabili
for run in RUNS:
    d = g['carica'](run); R = list(csv.DictReader(open(f'{RISU}/catena_3cm_{run}.csv')))
    idx = np.array([int(r['b']) for r in R]); P = np.array([[float(r['x_cam']), float(r['y_cam']), float(r['yaw_cam'])] for r in R])
    fase = np.array([r['fase'] for r in R]); Po = np.array([[float(r['x_odom']), float(r['y_odom']), float(r['yaw_odom'])] for r in R])
    ROT = float(np.median(P[:30, 2])); c, s = math.cos(-ROT), math.sin(-ROT); x0, y0 = P[0, 0], P[0, 1]
    road = lambda Q: np.c_[c*(Q[:, 0]-x0) - s*(Q[:, 1]-y0), s*(Q[:, 0]-x0) + c*(Q[:, 1]-y0), Q[:, 2]-ROT]
    Pr, Por = road(P), road(Po)
    # estensione: angoli della BEV per ogni posa
    corn = g['pix2veh'](np.array([[0, 0], [W, 0], [0, H], [W, H]], float)); ext = []
    for x, y, t in Pr:
        ct, st = math.cos(t), math.sin(t); ext += [(x+ct*a-st*b, y+st*a+ct*b) for a, b in corn]
    ext = np.array(ext); xmin, ymin = ext.min(0)-0.1; xmax, ymax = ext.max(0)+0.1
    CW, CH = int((xmax-xmin)/RES), int((ymax-ymin)/RES)
    acc = np.zeros((CH, CW, 3), np.float32); wsum = np.zeros((CH, CW), np.float32); bsum = np.zeros((CH, CW), np.float32)
    for k, (x, y, t) in zip(idx, Pr):
        im = np.array(d['F'][k]).astype(np.float32); m = g['valido'](np.array(d['F'][k])).astype(np.float32)*wrow
        ct, st = math.cos(t), math.sin(t)
        M = (np.array([[1/RES, 0, -xmin/RES], [0, -1/RES, ymax/RES], [0, 0, 1]]) @ np.array([[ct, -st, x], [st, ct, y], [0, 0, 1]]) @ np.vstack([MA, [0, 0, 1]]))[:2]
        bl = (cv2.inRange(cv2.cvtColor(np.array(d['F'][k]), cv2.COLOR_BGR2HSV), (85, 40, 40), (135, 255, 255)) > 0).astype(np.float32)
        acc += cv2.warpAffine(im*m[..., None], M, (CW, CH)); wsum += cv2.warpAffine(m.astype(np.float32), M, (CW, CH)); bsum += cv2.warpAffine(bl*m, M, (CW, CH))
    mos = (acc/np.maximum(wsum, 1e-3)[..., None]).clip(0, 255).astype(np.uint8); mos[wsum < 0.05] = 255
    cv2.imwrite(f'{RISU}/mappa_{run}.png', mos)
    # maschera binaria del nastro blu: frazione di osservazioni "blu" > 0.4, pulizia morfologica
    frac = bsum/np.maximum(wsum, 1e-3); mask = ((frac > 0.3) & (wsum > 0.3)).astype(np.uint8)*255
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)); mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    n, lab, st, _ = cv2.connectedComponentsWithStats(mask)
    for i in range(1, n):
        if st[i, cv2.CC_STAT_AREA] < 60: mask[lab == i] = 0                    # toglie macchie < ~10 cm2
    cv2.imwrite(f'{RISU}/maschera_blu_{run}.png', mask)
    cv2.imwrite(f'{RISU}/area_osservata_{run}.png', ((wsum > 0.3)*255).astype(np.uint8))
    import json
    json.dump(dict(run=run, risoluzione_m_per_px=RES, x_min_m=float(xmin), y_max_m=float(ymax), larghezza_px=CW, altezza_px=CH,
                   convenzione='colonna = (x - x_min)/ris, riga = (y_max - y)/ris; x lungo la direzione iniziale dell auto, y a sinistra; origine = asse posteriore alla partenza',
                   rotta_iniziale_rad_nel_frame_odom=ROT, origine_nel_frame_odom_m=[float(x0), float(y0)],
                   maschera='maschera_blu: 255 = nastro blu (osservato blu in >30% dei frame, tonalita 85-135, saturazione >40), 0 = altro; area_osservata: 255 = pavimento visto dalla camera'),
              open(f'{RISU}/mappa_{run}.json', 'w'), indent=1)
    ov = mos.copy(); ov[mask > 0] = (0, 0, 255); cv2.imwrite(f'{RISU}/_verifica_maschera_{run}.png', cv2.addWeighted(mos, 0.5, ov, 0.5, 0))
    fig, ax = plt.subplots(figsize=(max(8, CW/90), max(4, CH/90)))
    ax.imshow(cv2.cvtColor(mos, cv2.COLOR_BGR2RGB), extent=[xmin, xmin+CW*RES, ymax-CH*RES, ymax])
    for ps, col in [('avanti', 'tab:blue'), ('retro', 'tab:red'), ('ferma', 'gray')]:
        m = fase == ps
        ax.plot(Pr[m, 0], Pr[m, 1], '.', ms=2.5, color=col, label=f'asse posteriore – {ps} (camera)')
    ax.plot(Por[:, 0], Por[:, 1], '--', color='k', lw=0.8, alpha=0.6, label='asse posteriore – odometria')
    ax.plot(Pr[0, 0], Pr[0, 1], 'go', ms=7, label='partenza'); ax.plot(Pr[-1, 0], Pr[-1, 1], 'rs', ms=7, label='arrivo')
    ax.set_xticks(np.arange(math.floor(xmin*2)/2, xmax, 0.5)); ax.set_yticks(np.arange(math.floor(ymin*2)/2, ymax, 0.5)); ax.grid(alpha=0.4)
    ax.set_xlabel('x [m] (direzione iniziale)'); ax.set_ylabel('y [m]'); ax.set_aspect('equal')
    ax.set_title(f'{run} – mappa del pavimento ({g["cfg"]["nome"]}, pose: IMU + phaseCorrelate + ECC traslazione, {RES*1000:.0f} mm/px)')
    ax.legend(fontsize=7, loc='best'); fig.tight_layout(); fig.savefig(f'{RISU}/mappa_annotata_{run}.png', dpi=110); plt.close(fig)
    print(run, f'mappa {CW}x{CH} px = {CW*RES:.2f} x {CH*RES:.2f} m', flush=True)
