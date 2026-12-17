"""Membro A – stalli dalla maschera binaria della mappa (0/255), senza rettifiche e senza aggiungere linee.
Uso: python3 estrai_stalli.py <cartella_mappa> [dichiarata|fughe]
Riferimento mappa: origine = pixel in basso a sinistra, X verso destra (colonne), Y verso l'alto (righe), in metri.
L'auto percorre la mappa dal basso verso l'alto (+Y). Lato 'destra'/'sinistra' = rispetto al verso di marcia."""
import sys, json, math, numpy as np, cv2, yaml
d = sys.argv[1]; modo = sys.argv[2] if len(sys.argv) > 2 else 'dichiarata'
k = (cv2.imread(f'{d}/Maschera.png', 0) > 127).astype(np.uint8); H, W = k.shape
if modo == 'fughe':
    sf = json.load(open(f'{d}/scala_fughe.json')); SX, SY = sf['mm_per_px_trasversale']/1000, sf['mm_per_px_lungo_marcia']/1000
else: SX = SY = 3.7344/1000
NASTRO_M = 0.0145                                   # larghezza del nastro misurata a nastro (10/12)
P2M = lambda c, r: (c*SX, (H-1-r)*SY)               # pixel -> metri

# 1. separa tratti longitudinali (verticali) e trasversali (orizzontali)
ver = cv2.morphologyEx(k, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_RECT, (1, 15)))
hor = cv2.morphologyEx(k, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_RECT, (15, 1)))

def segmenti(maschera, asse):
    """componenti connesse -> retta robusta. asse 'v': col = a + b*riga ; asse 'h': riga = a + b*col"""
    n, lab, st, _ = cv2.connectedComponentsWithStats(maschera); out = []
    for i in range(1, n):
        ys, xs = np.nonzero(lab == i)
        if len(xs) < 25: continue
        t, u = (ys, xs) if asse == 'v' else (xs, ys)            # t = coordinata lungo la linea, u = trasversale
        b, a = np.polyfit(t, u, 1); r = u - (a + b*t)
        out.append(dict(a=a, b=b, t0=int(t.min()), t1=int(t.max()), n=len(xs), res=float(np.std(r))))
    return out

def raggruppa(segs, tmid, tol=7, salto=40):
    """unisce i segmenti sulla stessa retta (posizione a tmid entro tol px, pendenza simile, estremi distanti < salto px)"""
    segs = sorted(segs, key=lambda s: s['a'] + s['b']*tmid); gruppi = []
    for s in segs:
        u = s['a'] + s['b']*tmid; dove = None
        for g in gruppi:
            if abs(u - g['u']) < tol and abs(s['b'] - g['b']) < 0.08 and any(max(s['t0'], q['t0']) - min(s['t1'], q['t1']) < salto for q in g['segs']):
                dove = g; break
        if dove: dove['segs'].append(s)
        else: gruppi.append(dict(u=u, b=s['b'], segs=[s]))
    return gruppi

def fit_gruppo(maschera, g, asse, banda=4):
    """rifit robusto con i pixel della maschera vicini alla retta del gruppo; copertura = frazione osservata"""
    s0 = max(g['segs'], key=lambda s: s['n']); a, b = s0['a'], s0['b']; t0 = min(s['t0'] for s in g['segs']); t1 = max(s['t1'] for s in g['segs'])
    ys, xs = np.nonzero(maschera); t, u = (ys, xs) if asse == 'v' else (xs, ys)
    for _ in range(3):
        sel = (np.abs(u - (a + b*t)) < banda) & (t >= t0) & (t <= t1)
        if sel.sum() < 10: break
        b, a = np.polyfit(t[sel], u[sel], 1)
    return dict(a=a, b=b, t0=t0, t1=t1, n=int(sel.sum()))

def copertura(a, b, t0, t1, asse):
    """frazione della retta (da t0 a t1) con pixel di segnaletica entro 3 px"""
    ts = np.arange(int(t0), int(t1)+1); us = np.round(a + b*ts).astype(int); hit = 0
    for t, u in zip(ts, us):
        r, c = (t, u) if asse == 'v' else (u, t)
        if 0 <= r < H and 0 <= c < W and k[max(0, r-3):r+4, max(0, c-3):c+4].any(): hit += 1
    return hit/max(1, len(ts))

def interseca(lv, lh):
    """lv: col = a + b*riga ; lh: riga = a + b*col -> (col, riga)"""
    # col = av + bv*(ah + bh*col) -> col (1 - bv*bh) = av + bv*ah
    c = (lv['a'] + lv['b']*lh['a'])/(1 - lv['b']*lh['b']); return c, lh['a'] + lh['b']*c

# 2. linee trasversali: definiscono la zona degli stalli
HS = [fit_gruppo(hor, g, 'h') for g in raggruppa(segmenti(hor, 'h'), W/2)]
HS = [h for h in HS if (h['t1']-h['t0'])*SX > 0.15 and abs(h['b']) < 0.15]
zona = (min(h['a'] + h['b']*(h['t0']+h['t1'])/2 for h in HS) - 40, max(h['a'] + h['b']*(h['t0']+h['t1'])/2 for h in HS) + 40)
# 3. linee longitudinali nella zona degli stalli
segv = [s for s in segmenti(ver, 'v') if s['t1'] >= zona[0] and s['t0'] <= zona[1] and abs(s['b']) < 0.2]
rmid = (zona[0] + zona[1])/2
VS = [fit_gruppo(ver, g, 'v') for g in raggruppa(segv, rmid)]
VS = [v for v in VS if v['n'] > 60]
for v in VS: v['u_mid'] = v['a'] + v['b']*rmid
VS.sort(key=lambda v: v['u_mid'])
# 4. lati: le trasversali si dividono in due gruppi lungo X (sinistra e destra della corsia)
cx = np.array([(h['t0']+h['t1'])/2 for h in HS]); o = np.argsort(cx); salto = np.argmax(np.diff(cx[o])) if len(cx) > 1 else 0
centro = (cx[o][salto] + cx[o][salto+1])/2 if len(cx) > 1 else W/2
lato_di = lambda h: 'sinistra' if (h['t0']+h['t1'])/2 < centro else 'destra'
def piu_vicina(x):     # retta longitudinale piu' vicina alla colonna x (a meta' zona)
    return min(VS, key=lambda v: abs(v['u_mid'] - x))
stalli = []
linee_corsia = {}
for lato in ['sinistra', 'destra']:
    tr = sorted([h for h in HS if lato_di(h) == lato], key=lambda h: h['a'] + h['b']*(h['t0']+h['t1'])/2, reverse=True)  # dal basso (righe grandi) all'alto
    if not tr: continue
    # linea interna = vicino all'estremo delle trasversali verso la corsia; esterna = all'estremo opposto
    x_int = np.median([h['t1'] if lato == 'sinistra' else h['t0'] for h in tr]); x_est = np.median([h['t0'] if lato == 'sinistra' else h['t1'] for h in tr])
    lin_int, lin_est = piu_vicina(x_int), piu_vicina(x_est); linee_corsia[lato] = lin_int
    for i, (h1, h2) in enumerate(zip(tr, tr[1:])):
        P = [interseca(lin_int, h1), interseca(lin_est, h1), interseca(lin_est, h2), interseca(lin_int, h2)]
        Pm = np.array([P2M(c, r) for c, r in P])
        lung = 0.5*(np.linalg.norm(Pm[0]-Pm[3]) + np.linalg.norm(Pm[1]-Pm[2])); prof = 0.5*(np.linalg.norm(Pm[0]-Pm[1]) + np.linalg.norm(Pm[3]-Pm[2]))
        if not (0.5 < lung < 1.2 and 0.2 < prof < 0.6): continue
        cov = dict(trasversale_1=copertura(h1['a'], h1['b'], min(P[0][0], P[1][0]), max(P[0][0], P[1][0]), 'h'),
                   trasversale_2=copertura(h2['a'], h2['b'], min(P[2][0], P[3][0]), max(P[2][0], P[3][0]), 'h'),
                   esterno=copertura(lin_est['a'], lin_est['b'], min(P[1][1], P[2][1]), max(P[1][1], P[2][1]), 'v'),
                   lato_corsia=copertura(lin_int['a'], lin_int['b'], min(P[0][1], P[3][1]), max(P[0][1], P[3][1]), 'v'))
        lati_chiusi = sum(cov[x] > 0.7 for x in ('trasversale_1', 'trasversale_2', 'esterno'))
        asse_corsia = Pm[3] - Pm[0]; psi = math.atan2(asse_corsia[1], asse_corsia[0])
        stalli.append(dict(id=f'{lato[0].upper()}{i+1}', lato=lato, angoli_m=[[round(float(x), 4), round(float(y), 4)] for x, y in Pm],
                           centro_m=[round(float(v), 4) for v in Pm.mean(0)], heading_rad=round(psi, 4),
                           lunghezza_centri_m=round(lung, 4), profondita_centri_m=round(prof, 4),
                           lunghezza_interna_m=round(lung - NASTRO_M, 4), profondita_interna_m=round(prof - NASTRO_M, 4),
                           copertura_lati={k_: round(v, 2) for k_, v in cov.items()},
                           confidenza=round(float(np.mean([cov['trasversale_1'], cov['trasversale_2'], cov['esterno']])), 2),
                           completo=lati_chiusi == 3))
def retta_m(l, asse):
    """retta longitudinale in metri: punti agli estremi osservati"""
    r0, r1 = l['t0'], l['t1']; return [list(map(lambda v: round(float(v), 4), P2M(l['a'] + l['b']*r, r))) for r in (r1, r0)]
scena = dict(mappa=d, scala=modo, mm_per_px=[SX*1000, SY*1000], dimensione_px=[W, H], nastro_m=NASTRO_M,
             riferimento='origine pixel in basso a sinistra; X a destra, Y in alto (verso di marcia); metri',
             corsia=dict(linea_sinistra=retta_m(linee_corsia['sinistra'], 'v'), linea_destra=retta_m(linee_corsia['destra'], 'v'),
                         larghezza_centri_m=round(float((linee_corsia['destra']['u_mid'] - linee_corsia['sinistra']['u_mid'])*SX), 4)),
             stalli=stalli)
def py(o):
    if isinstance(o, dict): return {k_: py(v) for k_, v in o.items()}
    if isinstance(o, (list, tuple)): return [py(v) for v in o]
    if isinstance(o, (np.floating,)): return float(o)
    if isinstance(o, (np.integer,)): return int(o)
    if isinstance(o, np.bool_): return bool(o)
    return o
scena = py(scena)
out = f'{d}/scena_{modo}.yaml'; yaml.safe_dump(scena, open(out, 'w'), sort_keys=False, allow_unicode=True)
# immagine di controllo
img = cv2.cvtColor(k*255, cv2.COLOR_GRAY2BGR)//3; mp = cv2.imread(f'{d}/Mappa.png'); img = cv2.addWeighted(mp, 0.6, img, 0.4, 0)
for v in VS: cv2.line(img, (int(v['a'] + v['b']*v['t0']), v['t0']), (int(v['a'] + v['b']*v['t1']), v['t1']), (255, 200, 0), 1)
for h in HS: cv2.line(img, (h['t0'], int(h['a'] + h['b']*h['t0'])), (h['t1'], int(h['a'] + h['b']*h['t1'])), (255, 200, 0), 1)
for s in stalli:
    pts = np.array([[c/SX, H-1-y/SY] for c, y in s['angoli_m']], np.int32)
    col = (0, 220, 0) if s['completo'] else (0, 200, 255); cv2.polylines(img, [pts], True, col, 2)
    cx, cy = pts.mean(0).astype(int); cv2.putText(img, s['id'], (cx-12, cy+5), 0, 0.6, col, 2)
cv2.imwrite(f'{d}/stalli_{modo}.png', img)
print(f"{d} [{modo}] corsia {scena['corsia']['larghezza_centri_m']:.3f} m tra i centri; linee long. {len(VS)}, trasversali {len(HS)}")
for s in stalli: print(f"  {s['id']:3s} {s['lato']:9s} lunghezza {s['lunghezza_centri_m']*100:5.1f} cm (interna {s['lunghezza_interna_m']*100:5.1f}), profondita {s['profondita_centri_m']*100:5.1f} cm (interna {s['profondita_interna_m']*100:5.1f}), confidenza {s['confidenza']:.2f}, completo {s['completo']}, copertura {s['copertura_lati']}")
