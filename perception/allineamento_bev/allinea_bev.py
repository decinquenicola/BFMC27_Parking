"""Allineamento offline dei frame BEV: pre-allineamento odometrico + phaseCorrelate (piano Membro 2, Boschina 03/12/2026).
Uso: python3 allinea_bev.py <config.json> <comando> [run ...]
  comandi: test | confronto | catena
Convenzioni: pixel BEV (u destra, v basso); veicolo x avanti = (V0-v)/S, y sinistra = (U0-u)/S.
Tempo = log_time del bag; posa odometrica interpolata a t - ritardo e scalata di K_odom."""
import sys, os, json, math, time, csv, numpy as np, cv2
cfg = json.load(open(sys.argv[1])); CMD = sys.argv[2]; RUNS = sys.argv[3:] or ['run_on_01', 'run_on_02', 'run_on_03']
W, H = cfg['W'], cfg['H']
if 'affine_pix2veh' in cfg:   # mappa pixel -> auto generica (scale diverse, rotazione)
    MA = np.array(cfg['affine_pix2veh']); MA3 = np.vstack([MA, [0, 0, 1]]); MAi = np.linalg.inv(MA3)[:2]
    S = 1/np.sqrt(abs(np.linalg.det(MA[:, :2]))); U0, V0 = cv2.perspectiveTransform(np.float32([[[0, 0]]]), MAi.astype(np.float64) @ np.eye(3) if False else np.vstack([MAi, [0, 0, 1]]))[0, 0]
else:
    S, U0, V0 = cfg['S'], cfg['U0'], cfg['V0']; MA = np.array([[0, -1/S, V0/S], [-1/S, 0, U0/S]]); MAi = np.linalg.inv(np.vstack([MA, [0, 0, 1]]))[:2]
_BASE = os.path.dirname(os.path.abspath(__file__)); CACHE = os.path.expanduser(cfg['cache']); CACHE = CACHE if os.path.isabs(CACHE) else os.path.join(_BASE, CACHE); OUT = os.path.join(_BASE, 'risultati', cfg['nome'] + os.environ.get('TAG', '')); os.makedirs(OUT, exist_ok=True)
R0, R1, C0, C1 = cfg['roi']; PC = np.float32([(C0+C1)/2, (R0+R1)/2])
# phaseCorrelate di OpenCV introduce uno scarto di 0.5 px se la ROI non ha dimensioni ottimali per la DFT
assert cv2.getOptimalDFTSize(R1-R0) == R1-R0 and cv2.getOptimalDFTSize(C1-C0) == C1-C0, 'ROI con dimensioni non ottimali per la DFT'

def carica(run):
    D = np.load(f'{CACHE}/{run}{cfg.get("suffisso_npz", "")}.npz'); F = np.load(f'{CACHE}/{run}{cfg["suffisso_frame"]}', mmap_mode='r')
    t = D[cfg['campo_tempi']]; o = D['odo']; tt = t - cfg['ritardo_s']; K = cfg['K_odom']
    X = K*np.interp(tt, o[:, 0], o[:, 1]); Y = K*np.interp(tt, o[:, 0], o[:, 2]); TH = np.interp(tt, o[:, 0], np.unwrap(o[:, 3]))
    s = np.r_[0, np.cumsum(np.hypot(np.diff(X), np.diff(Y)))]
    v = np.interp(t, D['enc'][:, 0], D['enc'][:, 1])
    return dict(F=F, t=t, X=X, Y=Y, TH=TH, s=s, v=v)

def pix2veh(p): return p @ MA[:, :2].T + MA[:, 2]
def veh2pix(q): return q @ MAi[:, :2].T + MAi[:, 2]
def warp_odom(d, i, j):
    """matrice 2x3: pixel del frame i -> pixel del frame j (suolo fermo, auto che si muove)"""
    dth = d['TH'][i]-d['TH'][j]; c, sn = math.cos(dth), math.sin(dth); cj, sj = math.cos(d['TH'][j]), math.sin(d['TH'][j])
    dX, dY = d['X'][i]-d['X'][j], d['Y'][i]-d['Y'][j]; t = np.array([cj*dX+sj*dY, -sj*dX+cj*dY])
    P = np.float32([[60, 20], [260, 20], [W/2, H-15]]); q = pix2veh(P) @ np.array([[c, sn], [-sn, c]]) + t
    return cv2.getAffineTransform(P, np.float32(veh2pix(q)))

def grigio(img): return cv2.cvtColor(np.asarray(img), cv2.COLOR_BGR2GRAY).astype(np.float32)
def valido(img): return cv2.erode(((np.asarray(img).sum(2) > 30)).astype(np.uint8), np.ones((7, 7), np.uint8))
WIN = cv2.createHanningWindow((C1-C0, R1-R0), cv2.CV_32F)
def phase(a, b, ma, mb):
    """phaseCorrelate su ROI, regione non valida riempita con la media (niente bordi artificiali). Ritorna (dx,dy), risposta."""
    m = (ma & mb)[R0:R1, C0:C1].astype(bool); A = a[R0:R1, C0:C1].copy(); B = b[R0:R1, C0:C1].copy()
    if m.mean() < 0.5: return np.array([np.nan, np.nan]), 0.0, float(m.mean())
    A[~m] = A[m].mean(); B[~m] = B[m].mean()
    (dx, dy), r = cv2.phaseCorrelate(A, B, WIN); return np.array([dx, dy]), r, float(m.mean())
def preallinea(gi, vi, gj, vj, Wo):
    ai = cv2.warpAffine(gi, Wo, (W, H), flags=cv2.INTER_LINEAR); av = cv2.warpAffine(vi, Wo, (W, H), flags=cv2.INTER_NEAREST)
    return phase(ai, gj, av, vj)
def applica(Wm, p): return Wm[:, :2] @ p + Wm[:, 2]

if CMD == 'test':
    # trasformazione nota: rotazione 2 deg attorno all'asse posteriore + traslazione; "odometria" con errore noto
    d = carica(RUNS[0]); k = int(np.argmax(d['s'] > 2.0)); img = np.array(d['F'][k]); gi, vi = grigio(img), valido(img)
    out = []
    for ang, tx, ty, ex, ey in [(0, 0, 12, 0, 0), (0, 0, 12, 4, -3), (2, 3, 10, 4, -3), (-3, -5, 8, -6, 5), (5, 0, 6, 8, 8)]:
        Wt = cv2.getRotationMatrix2D((U0, V0), ang, 1.0); Wt[:, 2] += (tx, ty)
        gj = cv2.warpAffine(gi, Wt, (W, H)); vj = cv2.warpAffine(vi, Wt, (W, H), flags=cv2.INTER_NEAREST)
        Wo = Wt.copy(); Wo[:, 2] += (ex, ey)              # odometria sbagliata di (ex,ey) px
        sh, r, f = preallinea(gi, vi, gj, vj, Wo); Wc = Wo.copy(); Wc[:, 2] += sh
        err_o = np.linalg.norm(applica(Wo, PC)-applica(Wt, PC)); err_c = np.linalg.norm(applica(Wc, PC)-applica(Wt, PC))
        cc, We = cv2.findTransformECC(gi, gj, Wo.astype(np.float32), cv2.MOTION_EUCLIDEAN, (3, 100, 1e-6), vi, 5)
        err_e = np.linalg.norm(applica(We, PC)-applica(Wt, PC))
        out.append((ang, tx, ty, ex, ey, sh[0], sh[1], r, err_o, err_c, err_e))
        print(f'vera: rot {ang:+} deg, trasl ({tx},{ty}) | errore odom ({ex},{ey}) -> residuo misurato ({sh[0]:+.2f},{sh[1]:+.2f}) risp {r:.2f} | errore: odom {err_o:.2f} px, corretto {err_c:.2f} px, ECC {err_e:.2f} px')
    ok = all(o[9] < 0.5 for o in out); print('TEST', 'SUPERATO' if ok else 'NON SUPERATO', '(errore corretto < 0.5 px in tutti i casi)')
    with open(f'{OUT}/test_sintetico.csv', 'w', newline='') as fh:
        w = csv.writer(fh); w.writerow(['rot_deg', 'tx_px', 'ty_px', 'err_odom_x', 'err_odom_y', 'residuo_x', 'residuo_y', 'risposta', 'err_odom_px', 'err_corretto_px', 'err_ecc_px']); w.writerows(out)

if CMD == 'confronto':
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    GAP, NPAIR = 0.06, 220; riass = []
    for run in RUNS:
        d = carica(run); n = len(d['t']); rng = np.random.default_rng(0); cand = []
        for i in range(n):
            j = int(np.searchsorted(d['s'], d['s'][i]+GAP))
            if j < n and d['t'][j]-d['t'][i] < 1.5: cand.append((i, j))
        cand = [cand[k] for k in sorted(rng.choice(len(cand), min(NPAIR, len(cand)), replace=False))]
        rows = []
        for i, j in cand:
            Ii, Ij = np.array(d['F'][i]), np.array(d['F'][j]); gi, gj, vi, vj = grigio(Ii), grigio(Ij), valido(Ii), valido(Ij)
            Wo = warp_odom(d, i, j); p_o = applica(Wo, PC)
            t0 = time.perf_counter(); sh_raw, r_raw, _ = phase(gi, gj, vi, vj); t_raw = time.perf_counter()-t0
            t0 = time.perf_counter(); sh, r, frac = preallinea(gi, vi, gj, vj, Wo); t_pre = time.perf_counter()-t0
            Wc = Wo.copy(); Wc[:, 2] += sh; p_c = applica(Wc, PC); p_raw = PC + sh_raw
            acc = bool(r >= cfg['soglia_risposta'] and np.linalg.norm(sh) <= cfg['soglia_residuo_px'])
            p_fin = p_c if acc else p_o
            t0 = time.perf_counter()
            try: cc, We = cv2.findTransformECC(gi, gj, Wo.astype(np.float32), cv2.MOTION_EUCLIDEAN, (3, 100, 1e-6), vi, 5); p_e = applica(We, PC)
            except cv2.error: cc, p_e = np.nan, np.array([np.nan, np.nan])
            t_ecc = time.perf_counter()-t0
            fase = 'avanti' if d['v'][i] > 0.03 else ('retro' if d['v'][i] < -0.03 else 'ferma')
            rows.append(dict(run=run, i=i, j=j, t_i=d['t'][i], t_j=d['t'][j], ds_m=d['s'][j]-d['s'][i], dpsi_deg=math.degrees(d['TH'][j]-d['TH'][i]), fase=fase,
                             res_x=sh[0], res_y=sh[1], risposta=r, frazione_valida=frac, accettata=acc, raw_dx=sh_raw[0], raw_dy=sh_raw[1], raw_risposta=r_raw, ecc_cc=cc,
                             err_odom_px=np.linalg.norm(p_o-p_e), err_raw_px=np.linalg.norm(p_raw-p_e), err_pre_px=np.linalg.norm(p_c-p_e), err_finale_px=np.linalg.norm(p_fin-p_e),
                             t_raw_ms=t_raw*1e3, t_pre_ms=t_pre*1e3, t_ecc_ms=t_ecc*1e3))
        keys = list(rows[0].keys())
        with open(f'{OUT}/coppie_6cm_{run}.csv', 'w', newline='') as fh:
            w = csv.DictWriter(fh, keys); w.writeheader(); w.writerows(rows)
        A = lambda k: np.array([q[k] for q in rows], float); ok = A('ecc_cc') > 0.6
        e_raw, e_pre, e_fin, e_odo = A('err_raw_px')[ok], A('err_pre_px')[ok], A('err_finale_px')[ok], A('err_odom_px')[ok]
        rs = dict(run=run, coppie=len(rows), ecc_valide=int(ok.sum()), accettate_pct=100*A('accettata').mean(),
                  pre_entro2=100*np.mean(e_fin < 2), pre_mediana=np.median(e_fin), pre_p90=np.percentile(e_fin, 90),
                  raw_entro2=100*np.mean(e_raw < 2), raw_mediana=np.median(e_raw), raw_p90=np.percentile(e_raw, 90),
                  odom_mediana=np.median(e_odo), odom_p90=np.percentile(e_odo, 90),
                  t_raw_ms=np.median(A('t_raw_ms')), t_pre_ms=np.median(A('t_pre_ms')), t_ecc_ms=np.median(A('t_ecc_ms')))
        riass.append(rs)
        print(f"{run}: coppie {rs['coppie']}, ECC valide {rs['ecc_valide']}, accettate {rs['accettate_pct']:.0f}% | pre-allineato: entro 2 px {rs['pre_entro2']:.0f}%, mediana {rs['pre_mediana']:.2f}, p90 {rs['pre_p90']:.2f} px | grezzo: entro 2 px {rs['raw_entro2']:.0f}%, p90 {rs['raw_p90']:.1f} | odometria: mediana {rs['odom_mediana']:.2f}, p90 {rs['odom_p90']:.2f} | tempi ms: grezzo {rs['t_raw_ms']:.2f}, pre {rs['t_pre_ms']:.2f}, ECC {rs['t_ecc_ms']:.1f}", flush=True)
        # grafici
        fig, ax = plt.subplots(1, 3, figsize=(15, 4))
        b = np.linspace(0, 30, 61)
        ax[0].hist([e_raw.clip(0, 30), e_odo.clip(0, 30), e_fin.clip(0, 30)], bins=b, label=['phaseCorrelate grezzo', 'solo odometria', 'pre-allineato'], histtype='step', lw=1.5)
        ax[0].set_yscale('log'); ax[0].set_xlabel('distanza dall\'ECC [px]'); ax[0].legend(); ax[0].set_title(f'{run}: accordo con ECC (coppie a 6 cm)')
        ax[1].scatter(A('res_x'), A('res_y'), c=A('risposta'), s=10, cmap='viridis'); ax[1].set_xlabel('residuo x [px]'); ax[1].set_ylabel('residuo y [px]'); ax[1].set_title('residuo dopo pre-allineamento (colore = risposta)'); ax[1].axis('equal'); ax[1].grid()
        ax[2].boxplot([A('t_raw_ms'), A('t_pre_ms'), A('t_ecc_ms')], tick_labels=['grezzo', 'pre-allineato', 'ECC']); ax[2].set_yscale('log'); ax[2].set_ylabel('ms per coppia'); ax[2].set_title('tempi (PC)')
        fig.tight_layout(); fig.savefig(f'{OUT}/confronto_{run}.png', dpi=80); plt.close(fig)
    with open(f'{OUT}/riepilogo_confronto_' + '_'.join(RUNS) + '.csv', 'w', newline='') as fh:
        w = csv.DictWriter(fh, list(riass[0].keys())); w.writeheader(); w.writerows(riass)

def rel_da_warp(Wm):
    """matrice pixel a->b -> posa di b nel riferimento di a (R 2x2, t)"""
    qa = np.array([[0.6, 0.3], [0.9, -0.3], [0.5, -0.2]]); qb = pix2veh(np.array([applica(Wm, p) for p in veh2pix(qa)]))
    ma, mb = qa.mean(0), qb.mean(0); U, _, Vt = np.linalg.svd((qa-ma).T @ (qb-mb)); R = (U @ Vt).T
    if np.linalg.det(R) < 0: Vt[-1] *= -1; R = (U @ Vt).T
    t = mb - R @ ma; return R.T, -R.T @ t          # suolo: qb = R qa + t  ->  auto b in a: R^T, -R^T t

if CMD == 'catena':
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    STEP, RES = float(os.environ.get('PASSO_M', 0.03)), 0.005; MR0, MR1, MC0, MC1 = 8, 145, 100, 260       # parte della BEV usata nei mosaici
    riass = []
    for run in RUNS:
        d = carica(run); n = len(d['t'])
        sel = [0]; acc_ = 0.0
        for k in range(1, n):
            acc_ += math.hypot(d['X'][k]-d['X'][k-1], d['Y'][k]-d['Y'][k-1])
            if acc_ >= STEP: sel.append(k); acc_ = 0.0
        sel = np.array(sel)
        # pose: odometria e corretta (rotazione dall'odometria, traslazione da phaseCorrelate)
        Po = np.c_[d['X'][sel], d['Y'][sel], d['TH'][sel]]; Pc = Po.copy(); rows = []
        for m in range(1, len(sel)):
            a, b = sel[m-1], sel[m]; Ia, Ib = np.array(d['F'][a]), np.array(d['F'][b])
            Wo = warp_odom(d, a, b); sh, r, frac = preallinea(grigio(Ia), valido(Ia), grigio(Ib), valido(Ib), Wo)
            acc = bool(np.isfinite(sh).all() and r >= cfg['soglia_risposta'] and np.linalg.norm(sh) <= cfg['soglia_residuo_px'])
            Wc = Wo.copy()
            if acc: Wc[:, 2] += sh
            # --- raffinamento opzionale della rotazione con ECC euclideo (ROT_ECC = no | curve | sempre) ---
            modo = os.environ.get('ROT_ECC', 'no'); dpsi_o = math.degrees(math.atan2(Wo[1, 0], Wo[0, 0])); ecc_info = (np.nan, np.nan, 0.0, False)
            if modo in ('trasl', 'trasl_solo'):
                # ECC solo traslazione sul frame pre-allineato con l'IMU (rotazione dall'IMU)
                Ga, Gb = grigio(Ia), grigio(Ib); ai = cv2.warpAffine(Ga, Wo, (W, H)); av = cv2.warpAffine(valido(Ia), Wo, (W, H), flags=cv2.INTER_NEAREST) & valido(Ib)
                init = sh if (modo == 'trasl' and acc) else np.zeros(2)
                W0 = np.float32([[1, 0, init[0]], [0, 1, init[1]]]); t0e = time.perf_counter()
                try:
                    cce, We = cv2.findTransformECC(ai, Gb, W0, cv2.MOTION_TRANSLATION, (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 50, 1e-5), av, 5)
                    te = We[:, 2]; ok_e = bool(cce > 0.6 and np.linalg.norm(te) <= 10 and (not acc or modo == 'trasl_solo' or np.linalg.norm(te - sh) < 3))
                    if ok_e: Wc = Wo.copy(); Wc[:, 2] += te
                    ecc_info = (cce, float(np.linalg.norm(te - sh)) if acc else np.nan, (time.perf_counter()-t0e)*1e3, ok_e)
                except cv2.error: ecc_info = (np.nan, np.nan, (time.perf_counter()-t0e)*1e3, False)
            elif modo != 'no' and (modo == 'sempre' or abs(dpsi_o) > float(os.environ.get('ECC_SOGLIA_DEG', 1.0))):
                sc = float(os.environ.get('ECC_SCALA', 1.0)); Ga, Gb, Va = grigio(Ia), grigio(Ib), valido(Ia)
                if sc != 1.0: Ga, Gb, Va = cv2.resize(Ga, None, fx=sc, fy=sc), cv2.resize(Gb, None, fx=sc, fy=sc), cv2.resize(Va, None, fx=sc, fy=sc, interpolation=cv2.INTER_NEAREST)
                W0 = Wc.astype(np.float32).copy(); W0[:, 2] *= sc; t0e = time.perf_counter()
                try:
                    cce, We = cv2.findTransformECC(Ga, Gb, W0, cv2.MOTION_EUCLIDEAN, (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 50, 1e-5), Va, 5)
                    We[:, 2] /= sc; dpsi_e = math.degrees(math.atan2(We[1, 0], We[0, 0]))
                    ok_e = bool(cce > 0.6 and abs(dpsi_e - dpsi_o) < 2.0 and np.linalg.norm(applica(We, PC) - applica(Wc, PC)) < 3.0)
                    if ok_e: Wc = We.astype(np.float64)
                    ecc_info = (cce, dpsi_e, (time.perf_counter()-t0e)*1e3, ok_e)
                except cv2.error: ecc_info = (np.nan, np.nan, (time.perf_counter()-t0e)*1e3, False)
            Rr, tr = rel_da_warp(Wc); th = Pc[m-1, 2]; c, s_ = math.cos(th), math.sin(th)
            Pc[m, :2] = Pc[m-1, :2] + np.array([[c, -s_], [s_, c]]) @ tr; Pc[m, 2] = th + math.atan2(Rr[1, 0], Rr[0, 0])
            fase = 'avanti' if d['v'][b] > 0.03 else ('retro' if d['v'][b] < -0.03 else 'ferma')
            rows.append(dict(run=run, a=a, b=b, t_a=d['t'][a], t_b=d['t'][b], fase=fase, res_x=sh[0], res_y=sh[1], risposta=r, accettata=acc, dpsi_odom_deg=dpsi_o, ecc_cc=ecc_info[0], dpsi_ecc_deg=ecc_info[1], ecc_ms=ecc_info[2], ecc_usata=ecc_info[3],
                             x_odom=Po[m, 0], y_odom=Po[m, 1], yaw_odom=Po[m, 2], x_cam=Pc[m, 0], y_cam=Pc[m, 1], yaw_cam=Pc[m, 2]))
        with open(f'{OUT}/catena_{int(round(STEP*1000))}mm_{run}.csv' if STEP != 0.03 else f'{OUT}/catena_3cm_{run}.csv', 'w', newline='') as fh:
            w = csv.DictWriter(fh, list(rows[0].keys())); w.writeheader(); w.writerows(rows)
        # riferimento "strada": rotta iniziale
        mv = np.hypot(np.diff(Po[:, 0]), np.diff(Po[:, 1])) > 1e-4; ROT = float(np.median(Po[:-1, 2][mv][:30]))
        def to_road(P):
            c, s_ = math.cos(-ROT), math.sin(-ROT); x0, y0 = Po[0, 0], Po[0, 1]
            X = c*(P[:, 0]-x0) - s_*(P[:, 1]-y0); Y = s_*(P[:, 0]-x0) + c*(P[:, 1]-y0); return np.c_[X, Y, P[:, 2]-ROT]
        Ro, Rc = to_road(Po), to_road(Pc)
        # fasi: andata (prima della prima retro), retro, uscita (dopo l'ultima retro)
        fz = np.array(['ferma'] + [q['fase'] for q in rows]); rv = np.where(fz == 'retro')[0]
        passo = np.full(len(sel), 'altro', object)
        if len(rv):
            passo[:rv[0]] = 'andata'; passo[rv[0]:rv[-1]+1] = 'retro'; passo[rv[-1]+1:] = 'uscita'
        else: passo[:] = 'andata'
        dist_o = np.hypot(np.diff(Ro[:, 0]), np.diff(Ro[:, 1])).sum(); dist_c = np.hypot(np.diff(Rc[:, 0]), np.diff(Rc[:, 1])).sum()
        dfin = Rc[-1, :2]-Ro[-1, :2]
        # mosaici per traiettoria e per passata
        SOLO_POSE = os.environ.get('MOSAICI', '1') == '0'
        allp = np.vstack([Ro[:, :2], Rc[:, :2]]); xmin, ymin = allp.min(0)-1.3; xmax, ymax = allp.max(0)+1.3
        CW, CH = int((xmax-xmin)/RES), int((ymax-ymin)/RES)
        roi = np.zeros((H, W), np.float32); roi[MR0:MR1, MC0:MC1] = 1
        def mosaico(P, quali):
            acc_g = np.zeros((CH, CW, 3), np.float32); acc_b = np.zeros((CH, CW), np.float32); cnt = np.zeros((CH, CW), np.float32)
            for m in np.where(np.isin(passo, quali))[0]:
                k = sel[m]; im = np.array(d['F'][k]); vm = valido(im).astype(np.float32)*roi
                hsv = cv2.cvtColor(im, cv2.COLOR_BGR2HSV); bm = (cv2.inRange(hsv, (95, 80, 40), (130, 255, 255)) > 0).astype(np.float32)
                c, s_ = math.cos(P[m, 2]), math.sin(P[m, 2])
                Mv = np.vstack([MA, [0, 0, 1]]); Mw = np.array([[c, -s_, P[m, 0]], [s_, c, P[m, 1]], [0, 0, 1]])
                Mc = np.array([[1/RES, 0, -xmin/RES], [0, -1/RES, ymax/RES], [0, 0, 1]]); M = (Mc @ Mw @ Mv)[:2]
                acc_g += cv2.warpAffine(im.astype(np.float32)*vm[..., None], M, (CW, CH)); acc_b += cv2.warpAffine(bm*vm, M, (CW, CH)); cnt += cv2.warpAffine(vm, M, (CW, CH))
            g = (acc_g/np.maximum(cnt, 1e-3)[..., None]).clip(0, 255).astype(np.uint8); g[cnt < 0.5] = 0
            return g, acc_b/np.maximum(cnt, 1e-3), cnt
        mos = {}
        for nome, P in ([] if SOLO_POSE else [('odometria', Ro), ('camera', Rc)]):
            for ps in ['andata', 'uscita', 'retro']:
                mos[(nome, ps)] = mosaico(P, [ps])
            g_all = mosaico(P, ['andata', 'retro', 'uscita', 'altro'])[0]
            cv2.imwrite(f'{OUT}/mosaico_{nome}_{run}.png', g_all)
            # sovrapposizione blu: andata rosso, uscita verde
            ov = np.zeros((CH, CW, 3), np.uint8); ov[..., 2] = (mos[(nome, 'andata')][1] > 0.3)*255; ov[..., 1] = (mos[(nome, 'uscita')][1] > 0.3)*255
            ov[(mos[(nome, 'andata')][2] > 0.5) & (ov.sum(2) == 0)] = 40
            cv2.imwrite(f'{OUT}/sovrapposizione_blu_{nome}_{run}.png', ov)
        if not SOLO_POSE: np.savez_compressed(f'{OUT}/_mosaici_{run}.npz', **{f'{a}_{b}_blu': v[1].astype(np.float16) for (a, b), v in mos.items()},
                            **{f'{a}_{b}_cnt': (v[2] > 0.5) for (a, b), v in mos.items()}, xmin=xmin, ymax=ymax, res=RES)
        fig, ax = plt.subplots(1, 2, figsize=(15, 5))
        for P, nome, st in [(Ro, 'odometria', '--'), (Rc, 'camera (pre-allineata + phaseCorrelate)', '-')]:
            for ps, col in [('andata', 'tab:blue'), ('retro', 'tab:red'), ('uscita', 'tab:green'), ('altro', 'gray')]:
                m = passo == ps
                if m.any(): ax[0].plot(P[m, 0], P[m, 1], st, color=col, lw=1.2, label=f'{nome} - {ps}')
        ax[0].set_aspect('equal'); ax[0].grid(); ax[0].legend(fontsize=7); ax[0].set_xlabel('x lungo strada [m]'); ax[0].set_ylabel('y [m]'); ax[0].set_title(f'{run}: traiettorie (asse posteriore)')
        tt = d['t'][sel]-d['t'][0]; ax[1].plot(tt, (Rc[:, 1]-Ro[:, 1])*100, label='dy camera − odometria'); ax[1].plot(tt, (Rc[:, 0]-Ro[:, 0])*100, label='dx camera − odometria')
        for ps, col in [('retro', 'tab:red')]:
            m = np.where(passo == ps)[0]
            if len(m): ax[1].axvspan(tt[m[0]], tt[m[-1]], color=col, alpha=0.15, label='retromarcia')
        ax[1].set_xlabel('t [s]'); ax[1].set_ylabel('cm'); ax[1].grid(); ax[1].legend(); ax[1].set_title('differenza fra le due stime')
        fig.tight_layout(); fig.savefig(f'{OUT}/traiettorie_{run}.png' if STEP == 0.03 else f'{OUT}/_traiettorie_{int(STEP*1000)}mm_{run}.png', dpi=80); plt.close(fig)
        A = np.array([q['accettata'] for q in rows])
        rs = dict(run=run, passo_m=STEP, frame_catena=len(sel), accettate_pct=100*A.mean(), distanza_odom_m=dist_o, distanza_cam_m=dist_c, rapporto=dist_c/dist_o,
                  dx_finale_cm=dfin[0]*100, dy_finale_cm=dfin[1]*100,
                  dy_fine_andata_cm=float((Rc[passo == 'andata'][-1, 1]-Ro[passo == 'andata'][-1, 1])*100) if (passo == 'andata').any() else np.nan,
                  dy_fine_retro_cm=float((Rc[passo == 'retro'][-1, 1]-Ro[passo == 'retro'][-1, 1])*100) if (passo == 'retro').any() else np.nan)
        riass.append(rs); print({k: (round(v, 3) if isinstance(v, float) else v) for k, v in rs.items()}, flush=True)
    with open(f'{OUT}/riepilogo_catena_{int(round(STEP*1000))}mm_' + '_'.join(RUNS) + '.csv', 'w', newline='') as fh:
        w = csv.DictWriter(fh, list(riass[0].keys())); w.writeheader(); w.writerows(riass)

def retta_robusta(x, y, it=15):
    """y = a + b x con pesi di Huber (IRLS). Ritorna a, b, dispersione robusta (MAD) dei residui"""
    w = np.ones(len(x))
    for _ in range(it):
        A = np.c_[np.ones(len(x)), x]; sw = np.sqrt(w); a, b = np.linalg.lstsq(A*sw[:, None], y*sw, rcond=None)[0]
        r = y - a - b*x; s = 1.4826*np.median(np.abs(r - np.median(r))) + 1e-6; w = np.minimum(1, 1.345*s/np.maximum(np.abs(r), 1e-9))
    return a, b, s

if CMD == 'laterale':
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    righe = []
    for run in RUNS:
        Z = np.load(f'{OUT}/_mosaici_{run}.npz'); xmin, ymax, RES = float(Z['xmin']), float(Z['ymax']), float(Z['res'])
        fig, axs = plt.subplots(2, 1, figsize=(14, 7))
        for kk, nome in enumerate(['odometria', 'camera']):
            M = {}
            for ps in ['andata', 'uscita']:
                b = (Z[f'{nome}_{ps}_blu'].astype(np.float32) > 0.3).astype(np.uint8)
                M[ps] = cv2.morphologyEx(b, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_RECT, (41, 1)))   # solo tratti lungo strada (>=20 cm)
            cols = np.where((Z[f'{nome}_andata_cnt'] & Z[f'{nome}_uscita_cnt']).any(0))[0]
            # colonne dove entrambe le passate vedono una linea lungo strada
            both = cols[(M['andata'][:, cols].sum(0) > 0) & (M['uscita'][:, cols].sum(0) > 0)]
            if len(both) < 40: print(run, nome, 'tratto comune troppo corto'); continue
            c0, c1 = both.min(), both.max()
            prof = {ps: cv2.GaussianBlur(M[ps][:, c0:c1+1].sum(1).astype(np.float32).reshape(-1, 1), (1, 7), 2).ravel() for ps in M}
            from scipy.signal import find_peaks
            pk = {ps: find_peaks(prof[ps], distance=20, height=0.15*(c1-c0))[0] for ps in prof}
            ax = axs[kk]
            for pa in pk['andata']:
                if len(pk['uscita']) == 0: continue
                pu = pk['uscita'][np.argmin(np.abs(pk['uscita']-pa))]
                if abs(pu-pa)*RES > 0.15: continue
                fit = {}
                for ps, p0 in [('andata', pa), ('uscita', pu)]:
                    r0, r1 = max(0, min(pa, pu)-12), max(pa, pu)+12
                    yy, xx = np.nonzero(M[ps][r0:r1, c0:c1+1]); X = xmin + (xx+c0)*RES; Y = ymax - (yy+r0)*RES
                    if len(X) < 50: break
                    fit[ps] = retta_robusta(X, Y)
                if len(fit) < 2: continue
                xs = np.linspace(xmin+c0*RES, xmin+c1*RES, 3)
                dys = [(fit['uscita'][0]+fit['uscita'][1]*x) - (fit['andata'][0]+fit['andata'][1]*x) for x in xs]
                ang = math.degrees(math.atan(fit['uscita'][1]) - math.atan(fit['andata'][1]))
                righe.append(dict(run=run, traiettoria=nome, y_linea_m=fit['andata'][0]+fit['andata'][1]*xs[1], x_da_m=xs[0], x_a_m=xs[2], lunghezza_m=xs[2]-xs[0],
                                  dy_inizio_cm=dys[0]*100, dy_centro_cm=dys[1]*100, dy_fine_cm=dys[2]*100, diff_angolo_deg=ang,
                                  nitidezza_andata_mm=fit['andata'][2]*1000, nitidezza_uscita_mm=fit['uscita'][2]*1000))
                q = righe[-1]
                print(f"{run} {nome:9s} linea y={q['y_linea_m']:+.3f} m, tratto comune {q['x_da_m']:.2f}-{q['x_a_m']:.2f} m ({q['lunghezza_m']:.2f} m): uscita-andata {q['dy_inizio_cm']:+.1f} / {q['dy_centro_cm']:+.1f} / {q['dy_fine_cm']:+.1f} cm, angolo {q['diff_angolo_deg']:+.2f} deg | spessore robusto andata {q['nitidezza_andata_mm']:.1f} mm, uscita {q['nitidezza_uscita_mm']:.1f} mm", flush=True)
                for ps, col in [('andata', 'r'), ('uscita', 'g')]:
                    ax.plot(xs, [fit[ps][0]+fit[ps][1]*x for x in xs], col+'-', lw=1)
            for ps, col in [('andata', 'Reds'), ('uscita', 'Greens')]:
                yy, xx = np.nonzero(M[ps]); ax.scatter(xmin+xx*RES, ymax-yy*RES, s=0.2, c=col[0].lower() if False else ('red' if ps == 'andata' else 'green'), alpha=0.3)
            ax.axvspan(xmin+c0*RES, xmin+c1*RES, color='y', alpha=0.1); ax.set_title(f'{run} - {nome}: linee lungo strada (rosso andata, verde uscita) e rette robuste'); ax.grid(); ax.set_aspect('equal'); ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]')
        fig.tight_layout(); fig.savefig(f'{OUT}/laterale_{run}.png', dpi=80); plt.close(fig)
    with open(f'{OUT}/laterale_' + '_'.join(RUNS) + '.csv', 'w', newline='') as fh:
        w = csv.DictWriter(fh, list(righe[0].keys())); w.writeheader(); w.writerows(righe)
