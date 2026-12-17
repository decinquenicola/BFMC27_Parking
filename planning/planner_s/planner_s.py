"""Membro B – planner offline del parcheggio parallelo a S in retromarcia (curve di Bezier).
Uso: python3 planner_s.py <scena.yaml> [stallo|tutti] [cubica|quintica|entrambe]
Riferimento locale per ogni stallo: x lungo la corsia (verso di marcia), y verso lo stallo; y=0 = linea di corsia lato stallo.
La traiettoria e' quella dell'asse posteriore (modello bicicletta: kappa = tan(delta)/passo)."""
import sys, os, json, math, time, numpy as np, yaml
from math import comb
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
VP = yaml.safe_load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'vehicle_params.yaml')))
LB, LF, HW = VP['asse_post_a_paraurti_post_m'], VP['asse_post_a_paraurti_ant_m'], VP['larghezza_m']/2
KMAX = VP['margine_curvatura']/VP['raggio_minimo_m']; MARG = VP['margine_sicurezza_m']; V = VP['velocita_manovra_mps']
DMAX = math.atan(VP['passo_m']*1/VP['raggio_minimo_m'])
DKDS_MAX = math.radians(VP['velocita_sterzo_deg_s'])/(VP['passo_m'])/V        # limite di dkappa/ds dal servo (a delta ~ 0)

def bezier(P, n=400):
    """punti, tangente, curvatura, ascissa curvilinea di una Bezier di grado len(P)-1"""
    P = np.asarray(P, float); N = len(P)-1; t = np.linspace(0, 1, n)[:, None]
    B = lambda Q, m: sum(comb(m, i)*(1-t)**(m-i)*t**i*Q[i] for i in range(m+1))
    p = B(P, N); d1 = N*B(np.diff(P, axis=0), N-1); d2 = N*(N-1)*B(np.diff(P, 2, axis=0), N-2)
    sp = np.linalg.norm(d1, axis=1); k = (d1[:, 0]*d2[:, 1] - d1[:, 1]*d2[:, 0])/np.maximum(sp, 1e-9)**3
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
    return p, d1, k, s

def controlli(x0, y0, xg, yg, a, b, grado):
    """retromarcia da (x0,y0) a (xg,yg), entrambi con heading lungo +x. Punti di controllo sulle tangenti."""
    if grado == 3: return [(x0, y0), (x0-a, y0), (xg+b, yg), (xg, yg)]
    return [(x0, y0), (x0-a/2, y0), (x0-a, y0), (xg+b, yg), (xg+b/2, yg), (xg, yg)]   # quintica: kappa = 0 agli estremi

def ingombro(x, y, psi, m=0.0):
    c, s = math.cos(psi), math.sin(psi)
    return np.array([[x + c*dx - s*dy, y + s*dx + c*dy] for dx, dy in [(-LB-m, -HW-m), (LF+m, -HW-m), (LF+m, HW+m), (-LB-m, HW+m)]])

def bordo(poly, passo=0.01):
    out = []
    for p, q in zip(poly, np.roll(poly, -1, axis=0)):
        n = max(2, int(np.linalg.norm(q-p)/passo)); out.append(p + np.linspace(0, 1, n)[:, None]*(q-p))
    return np.vstack(out)

class Spazio:
    """Spazio percorribile nel riferimento locale dello stallo scelto, raster a 2 mm con trasformata di distanza.
    Percorribile = corsia U tutti gli stalli (a filo interno del nastro sui bordi esterni; il nastro fra corsia e stalli e
    fra stalli si puo' attraversare). Ostacoli = auto parcheggiate (rettangoli 42 x 20 cm al centro degli stalli occupati).
    scenario: 'liberi' (nessun altro stallo occupato) | 'occupati' (tutti gli altri stalli occupati)."""
    R = 0.002
    def __init__(s, scena, stallo, scenario, sconfino=0.0):
        import cv2
        e = scena['nastro_m']/2; A = np.array(stallo['angoli_m']); s.A0 = A[0]
        ex = (A[3]-A[0])/np.linalg.norm(A[3]-A[0]); ey = (A[1]-A[0])/np.linalg.norm(A[1]-A[0]); ey = ey - ex*np.dot(ey, ex); ey /= np.linalg.norm(ey)
        s.ex, s.ey = ex, ey; loc = lambda P: np.c_[(np.asarray(P)-A[0]) @ ex, (np.asarray(P)-A[0]) @ ey]
        s.L, s.D = stallo['lunghezza_centri_m'], stallo['profondita_centri_m']; s.st = (e, s.L-e, e, s.D-e)
        cor = scena['corsia']; ls, ld = loc(cor['linea_sinistra']), loc(cor['linea_destra'])
        s.Wc = abs(np.mean(ls[:, 1]) - np.mean(ld[:, 1])); s.co = (-s.Wc+e, -e)
        tutti = [loc(t['angoli_m']) for t in scena['stalli']]
        allp = np.vstack([ls, ld] + tutti); s.x0, s.y0 = allp[:, 0].min()-1.0, allp[:, 1].min()-0.3
        x1 = max(allp[:, 0].max(), s.L) + 2.6; W = int((x1-s.x0)/s.R); H = int((allp[:, 1].max()+0.3-s.y0)/s.R)
        # linee di corsia come rette (la corsia prosegue oltre il tratto osservato vicino agli stalli)
        retta = lambda Q: np.polyfit(Q[:, 0], Q[:, 1], 1) if abs(Q[1, 0]-Q[0, 0]) > 1e-6 else np.array([0, Q[:, 1].mean()])
        cs, cd = retta(ls), retta(ld); xs_ = np.array([s.x0, x1])
        ls = np.c_[xs_, np.polyval(cs, xs_)]; ld = np.c_[xs_, np.polyval(cd, xs_)]
        px = lambda P: np.round(np.c_[(P[:, 0]-s.x0)/s.R, (P[:, 1]-s.y0)/s.R]).astype(np.int32)
        m = np.zeros((H, W), np.uint8)
        cv2.fillPoly(m, [px(np.vstack([ls, ld[::-1]]))], 1)                       # corsia (centri delle linee)
        if sconfino > 0:   # ipotesi 'what-if': fascia oltre il bordo esterno delle linee di corsia considerata libera
            ym = (ls[:, 1].mean() + ld[:, 1].mean())/2; sh = sconfino + 2*e
            lato = os.environ.get('SCONFINO_LATO', 'stallo')   # 'stallo' | 'opposto' | 'entrambi'
            sp_ = lambda Q: 0 if (lato == 'stallo' and abs(Q[:, 1].mean()) > abs(ym)) or (lato == 'opposto' and abs(Q[:, 1].mean()) < abs(ym)) else 1
            ls2 = ls + [0, sp_(ls)*np.sign(ls[:, 1].mean()-ym)*sh]; ld2 = ld + [0, sp_(ld)*np.sign(ld[:, 1].mean()-ym)*sh]
            cv2.fillPoly(m, [px(np.vstack([ls2, ld2[::-1]]))], 1)
        for P in tutti: cv2.fillPoly(m, [px(P)], 1)                                  # stalli (centri delle linee)
        k = max(1, int(round(e/s.R))); m = cv2.erode(m, np.ones((2*k+1, 2*k+1), np.uint8))   # bordi esterni a filo interno del nastro
        s.ostacoli = []
        if scenario == 'occupati':
            for t, P in zip(scena['stalli'], tutti):
                if t['id'] == stallo['id']: continue
                c = P.mean(0); ux = (P[3]-P[0])/np.linalg.norm(P[3]-P[0]); uy = np.array([-ux[1], ux[0]])
                Q = np.array([c + sx*0.21*ux + sy*0.10*uy for sx, sy in [(-1, -1), (1, -1), (1, 1), (-1, 1)]])
                s.ostacoli.append(Q); cv2.fillPoly(m, [px(Q)], 0)
        din = cv2.distanceTransform(m, cv2.DIST_L2, 5)*s.R; dout = cv2.distanceTransform(1-m, cv2.DIST_L2, 5)*s.R
        s.d = np.where(m > 0, din, -dout).astype(np.float32); s.mask = m; s.stalli_loc = tutti; s.ls, s.ld = ls, ld
    def distanza(s, P):
        i = np.clip(((P[:, 1]-s.y0)/s.R).astype(int), 0, s.d.shape[0]-1); j = np.clip(((P[:, 0]-s.x0)/s.R).astype(int), 0, s.d.shape[1]-1)
        return s.d[i, j]
    def distanza_stallo(s, P):
        """distanza minima dei punti dai bordi interni dello stallo scelto (negativa se fuori)"""
        x, y = P[:, 0], P[:, 1]; return float(np.min(np.minimum.reduce([x-s.st[0], s.st[1]-x, y-s.st[2], s.st[3]-y])))

_U = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]], float)
_EDGE = np.vstack([_U[i] + t*(_U[(i+1) % 4]-_U[i]) for i in range(4) for t in np.linspace(0, 1, 6)[:-1]])   # 20 punti sul contorno
def ingombri(x, y, psi):
    """punti del contorno dell'ingombro per tutte le pose (vettorizzato)"""
    dx = np.where(_EDGE[:, 0] < 0, -LB, LF)*np.abs(_EDGE[:, 0]) if False else (( _EDGE[:, 0]+1)/2*(LF+LB) - LB)
    dy = _EDGE[:, 1]*HW
    c, s_ = np.cos(psi)[:, None], np.sin(psi)[:, None]
    return np.stack([x[:, None] + c*dx - s_*dy, y[:, None] + s_*dx + c*dy], -1).reshape(-1, 2)

def valuta(spazio, P, grado, solo_curvatura=False):
    p, d1, k, s = bezier(P, 160)
    psi = np.arctan2(-d1[:, 1], -d1[:, 0])      # retromarcia: l'auto guarda opposto alla direzione di moto
    kmax = np.max(np.abs(k))
    dk = np.max(np.abs(np.gradient(k, s))) if s[-1] > 0 else 0
    if solo_curvatura: return dict(kmax=float(kmax), dkds=float(dk))
    pts = ingombri(p[::3, 0], p[::3, 1], psi[::3])
    clear = float(np.min(spazio.distanza(pts)))
    return dict(p=p, psi=psi, k=k, s=s, kmax=float(kmax), dkds=float(dk), clear=clear, lung=float(s[-1]))

def pianifica(stallo, scena, grado, scenario='occupati', sconfino=0.0):
    sp = Spazio(scena, stallo, scenario, sconfino); L, D, Wc = sp.L, sp.D, sp.Wc
    xg0, yg0 = L/2 - (LF-LB)/2, D/2                     # obiettivo: auto centrata nello stallo
    slack_x = (sp.st[1]-sp.st[0] - (LB+LF))/2 - MARG; slack_y = (sp.st[3]-sp.st[2] - 2*HW)/2 - MARG
    slack_c = (sp.co[1]-sp.co[0] - 2*HW)/2 - MARG
    base = dict(spazio=sp, L=L, D=D, Wc=Wc, scenario=scenario)
    if slack_x < 0 or slack_y < 0: return dict(base, status='NO_SOLUTION', reason='stallo troppo piccolo per auto + margine')
    if slack_c < 0: return dict(base, status='NO_SOLUTION', reason='corsia troppo stretta per auto + margine')
    t0 = time.time(); best = None; n = 0; motivi = {'curvatura': 0, 'sterzo': 0, 'collisione': 0, 'fuori_stallo': 0}; yc = -Wc/2
    for y0 in np.linspace(yc - slack_c, yc + slack_c, 5):
        for dxg in np.linspace(-min(slack_x, 0.10), min(slack_x, 0.10), 5):
            for dyg in np.linspace(-min(slack_y, 0.03), min(slack_y, 0.03), 3):
                xg, yg = xg0 + dxg, yg0 + dyg
                for dx in np.arange(0.40, 1.81, 0.05):
                    for fa in (0.30, 0.40, 0.50, 0.60, 0.70):
                        for fb in (0.30, 0.40, 0.50, 0.60, 0.70):
                            a, b = fa*dx, fb*dx; P = controlli(xg+dx, y0, xg, yg, a, b, grado); n += 1
                            r0 = valuta(sp, P, grado, True)
                            if r0['kmax'] > KMAX: motivi['curvatura'] += 1; continue
                            if grado == 5 and r0['dkds'] > DKDS_MAX: motivi['sterzo'] += 1; continue
                            r = valuta(sp, P, grado)
                            if r['clear'] < MARG: motivi['collisione'] += 1; continue
                            fin = sp.distanza_stallo(ingombri(np.array([xg]), np.array([yg]), np.array([r['psi'][-1]])))
                            if fin < MARG: motivi['fuori_stallo'] += 1; continue
                            r['finale_cm'] = fin*100
                            costo = r['lung'] + 0.2*r['kmax'] - 2.0*min(r['clear'], 0.06) + 3*(abs(dxg) + abs(dyg))
                            if best is None or costo < best[0]: best = (costo, P, r, dict(y0=y0, xg=xg, yg=yg, dx=dx, a=a, b=b))
    ms = (time.time()-t0)*1000
    if best is None:
        m = max(motivi, key=motivi.get)
        return dict(base, status='NO_SOLUTION', reason=f'nessuna S singola; scarti: {motivi}', candidati=n, ms=ms)
    _, P, r, par = best
    return dict(base, status='OK', P=P, r=r, par=par, candidati=n, ms=ms, motivi=motivi)

def a_mappa(stallo, xy):
    """locale (x lungo corsia, y verso lo stallo; origine = angolo interno iniziale dello stallo) -> metri mappa"""
    A = np.array(stallo['angoli_m']); ex = (A[3]-A[0])/np.linalg.norm(A[3]-A[0]); ey = (A[1]-A[0])/np.linalg.norm(A[1]-A[0])
    ey = ey - ex*np.dot(ey, ex); ey /= np.linalg.norm(ey)
    return A[0] + xy[:, :1]*ex + xy[:, 1:2]*ey, ex, ey

if __name__ == '__main__':
    scena_f = sys.argv[1]; scelta = sys.argv[2] if len(sys.argv) > 2 else 'tutti'; gradi = {'cubica': [3], 'quintica': [5]}.get(sys.argv[3] if len(sys.argv) > 3 else 'entrambe', [3, 5])
    scenari = [sys.argv[4]] if len(sys.argv) > 4 and sys.argv[4] != 'entrambi' else ['occupati', 'liberi']
    sconf_cm = float(sys.argv[5]) if len(sys.argv) > 5 else 0.0
    scena = yaml.safe_load(open(scena_f)); out_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'risultati', os.path.basename(os.path.dirname(scena_f)) + '_' + scena['scala'])
    os.makedirs(out_dir, exist_ok=True); righe = []
    for st in scena['stalli']:
        if scelta != 'tutti' and st['id'] != scelta: continue
        for g, scen in [(g_, sc_) for sc_ in scenari for g_ in gradi]:
            R = pianifica(st, scena, g, scen, sconf_cm/100); nome = f"{st['id']}_{scen}_{'cubica' if g == 3 else 'quintica'}" + (f'_sconfino{sconf_cm:g}cm' if sconf_cm > 0 else '')
            riga = dict(stallo=st['id'], lato=st['lato'], completo=st['completo'], scenario=scen, curva=('cubica' if g == 3 else 'quintica'), sconfino_cm=sconf_cm, status=R['status'],
                        motivo=R.get('reason', ''), candidati=R.get('candidati', 0), tempo_ms=round(R.get('ms', 0)))
            if R['status'] == 'OK':
                r, par = R['r'], R['par']
                riga.update(lunghezza_m=round(r['lung'], 3), kappa_max=round(r['kmax'], 3), raggio_min_m=round(1/max(r['kmax'], 1e-9), 3),
                            dkds_max=round(r['dkds'], 2), distanza_min_cm=round(r['clear']*100, 1), distanza_finale_linee_cm=round(r['finale_cm'], 1), dx_partenza_m=round(par['dx'], 3),
                            y_partenza_rispetto_centro_corsia_cm=round((par['y0'] + R['Wc']/2)*100, 1),
                            errore_obiettivo_x_cm=round((par['xg'] - (R['L']/2 - (LF-LB)/2))*100, 1), errore_obiettivo_y_cm=round((par['yg'] - R['D']/2)*100, 1),
                            sterzo_da_fermo_deg=round(math.degrees(math.atan(VP['passo_m']*abs(r['k'][0]))), 1))
                # piano in coordinate mappa (ParkingPlan / ParkingSegment), campionato a 1 cm
                p, psi, k, s = r['p'], r['psi'], r['k'], r['s']
                si = np.arange(0, s[-1], 0.01); xi = np.interp(si, s, p[:, 0]); yi = np.interp(si, s, p[:, 1]); ki = np.interp(si, s, k); pi = np.interp(si, s, np.unwrap(psi))
                M, ex, ey = a_mappa(st, np.c_[xi, yi]); sgn = 1 if (ex[0]*ey[1] - ex[1]*ey[0]) > 0 else -1; psi_m = math.atan2(ex[1], ex[0]) + sgn*pi
                piano = dict(status='OK', reason='', planning_time_ms=R['ms'], min_clearance=r['clear'], stallo=st['id'], scena=scena_f,
                             segments=[dict(direction=-1, s=si.round(4).tolist(), x=M[:, 0].round(4).tolist(), y=M[:, 1].round(4).tolist(),
                                            psi=np.round(psi_m, 4).tolist(), kappa=(sgn*ki).round(4).tolist(), v=[-V]*len(si))])
                json.dump(piano, open(f'{out_dir}/piano_{nome}.json', 'w'))
            righe.append(riga); print(riga, flush=True)
            # grafico locale
            fig, ax = plt.subplots(1, 2, figsize=(14, 5), gridspec_kw=dict(width_ratios=[2.2, 1]))
            sp = R.get('spazio')
            if sp is not None:
                ext = [sp.x0, sp.x0 + sp.mask.shape[1]*sp.R, sp.y0, sp.y0 + sp.mask.shape[0]*sp.R]
                ax[0].imshow(sp.mask, origin='lower', extent=ext, cmap='Greys_r', vmin=-1.5, vmax=1.2, alpha=0.5)
                for P in sp.stalli_loc: ax[0].add_patch(Polygon(P, closed=True, fill=False, ec='b', lw=1.5))
                for Q in sp.ostacoli: ax[0].add_patch(Polygon(Q, closed=True, fc='#999999', ec='k', lw=1))
                ax[0].plot(*sp.ls.T, 'b-', lw=1.5); ax[0].plot(*sp.ld.T, 'b-', lw=1.5)
                ax[0].add_patch(Polygon([(sp.st[0], sp.st[2]), (sp.st[1], sp.st[2]), (sp.st[1], sp.st[3]), (sp.st[0], sp.st[3])], closed=True, fc='#c8ecd2', ec='g', alpha=0.6))
            if R['status'] == 'OK':
                r = R['r']; ax[0].plot(r['p'][:, 0], r['p'][:, 1], 'k-', lw=1.5, label='asse posteriore')
                for i in range(0, len(r['p']), 40):
                    ax[0].add_patch(Polygon(ingombro(r['p'][i, 0], r['p'][i, 1], r['psi'][i]), closed=True, fill=False, ec='tab:red', lw=0.6, alpha=0.6))
                ax[0].add_patch(Polygon(ingombro(r['p'][-1, 0], r['p'][-1, 1], r['psi'][-1]), closed=True, fill=False, ec='tab:red', lw=2))
                ax[0].add_patch(Polygon(ingombro(r['p'][0, 0], r['p'][0, 1], r['psi'][0]), closed=True, fill=False, ec='tab:blue', lw=2))
                ax[0].plot(*np.array(R['P']).T, 'o--', color='gray', ms=3, lw=0.6, label='punti di controllo')
                ax[1].plot(r['s'], r['k'], label='curvatura'); ax[1].axhline(KMAX, ls='--', c='r'); ax[1].axhline(-KMAX, ls='--', c='r', label='limite (90% di 1/R)')
                ax[1].set_xlabel('s [m]'); ax[1].set_ylabel('1/m'); ax[1].legend(); ax[1].grid()
            ax[0].set_aspect('equal'); ax[0].grid(alpha=0.3); ax[0].set_xlabel('x lungo la corsia [m]'); ax[0].set_ylabel('y verso lo stallo [m]')
            ax[0].set_title(f"{st['id']} ({st['lato']}) – altri stalli {R['scenario']} – {riga['curva']}" + (f" – sconfino {sconf_cm:g} cm" if sconf_cm > 0 else '') + f": {R['status']}", fontsize=10)
            if R['status'] == 'OK': ax[0].legend(loc='lower right', fontsize=8)
            if sp is not None: ax[0].set_xlim(-0.9, R['L'] + 1.9); ax[0].set_ylim(-R['Wc'] - 0.45, R['D'] + 0.1)
            fig.tight_layout(); fig.savefig(f'{out_dir}/piano_{nome}.png', dpi=90); plt.close(fig)
    import csv
    COL = ['stallo', 'lato', 'completo', 'scenario', 'curva', 'sconfino_cm', 'status', 'motivo', 'candidati', 'tempo_ms', 'lunghezza_m', 'kappa_max',
           'raggio_min_m', 'dkds_max', 'distanza_min_cm', 'distanza_finale_linee_cm', 'dx_partenza_m', 'y_partenza_rispetto_centro_corsia_cm',
           'errore_obiettivo_x_cm', 'errore_obiettivo_y_cm', 'sterzo_da_fermo_deg']
    import fcntl; _lk = open(f'{out_dir}/.lock', 'w'); fcntl.flock(_lk, fcntl.LOCK_EX)
    fcsv = f'{out_dir}/riepilogo.csv'; chiave = lambda r_: (r_['stallo'], r_['scenario'], r_['curva'], float(r_['sconfino_cm']))
    vecchie = list(csv.DictReader(open(fcsv))) if os.path.exists(fcsv) else []
    nuove = {chiave(r_) for r_ in righe}; tutte = [r_ for r_ in vecchie if 'sconfino_cm' in r_ and chiave(r_) not in nuove] + righe
    tutte.sort(key=lambda r_: (r_['stallo'], float(r_['sconfino_cm']), r_['scenario'] != 'occupati', r_['curva']))
    with open(fcsv, 'w', newline='') as fh:
        w = csv.DictWriter(fh, COL, extrasaction='ignore'); w.writeheader(); w.writerows(tutte)
