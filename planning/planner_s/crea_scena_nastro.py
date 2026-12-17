"""Scena ideale dalle misure a nastro (per M3).
Forma e dimensioni degli stalli = nastro (misure_nastro.yaml); posizione e asse della corsia = mappa
(scena_dichiarata.yaml). Nessuna modifica alla mappa: e' una scena separata, scala 'nastro'.
Uso: python3 crea_scena_nastro.py mappe/rettilineo_run03"""
import sys, os, yaml, numpy as np
cart = sys.argv[1]
sm = yaml.safe_load(open(os.path.join(cart, 'scena_dichiarata.yaml')))
mn = yaml.safe_load(open(os.path.join(cart, 'misure_nastro.yaml')))
st = {s['id']: s for s in sm['stalli']}
e = mn['nastro_m']; h = e / 2
# asse della corsia: media degli heading degli stalli osservati
psi = float(np.mean([s['heading_rad'] for s in sm['stalli']]))
u = np.array([np.cos(psi), np.sin(psi)]); n = np.array([u[1], -u[0]])   # n verso destra
pS, pD = np.array(st['S1']['angoli_m'][0]), np.array(st['D1']['angoli_m'][0])
O = (pS + pD) / 2                                    # centro corsia all'inizio degli stalli 1
c = mn['corsia_interna_m'] / 2 + h                    # centro della linea di corsia
P = lambda t, d: (O + t * u + d * n).round(4).tolist()
corsia = {'linea_sinistra': [P(-0.8, -c), P(2.2, -c)], 'linea_destra': [P(-0.8, c), P(2.2, c)],
          'larghezza_centri_m': round(2 * c, 4)}
stalli = []
for lato, ids, sgn in (('sinistra', ('S1', 'S2'), -1), ('destra', ('D1', 'D2'), 1)):
    t = float((np.array(st[ids[0]]['angoli_m'][0]) - O) @ u)   # inizio lungo la corsia, dalla mappa
    for i in ids:
        Li, Di = mn['stalli_interni_m'][i]; L, D = Li + e, Di + e
        a = [P(t, sgn * c), P(t, sgn * (c + D)), P(t + L, sgn * (c + D)), P(t + L, sgn * c)]
        stalli.append({'id': i, 'lato': lato, 'angoli_m': a,
                       'centro_m': P(t + L / 2, sgn * (c + D / 2)), 'heading_rad': round(psi, 4),
                       'lunghezza_centri_m': round(L, 4), 'profondita_centri_m': round(D, 4),
                       'lunghezza_interna_m': Li, 'profondita_interna_m': Di,
                       'copertura_lati': {'trasversale_1': 1.0, 'trasversale_2': 1.0, 'esterno': 1.0, 'lato_corsia': 1.0},
                       'confidenza': 1.0, 'completo': True})
        t += L
out = {'mappa': sm['mappa'], 'scala': 'nastro', 'mm_per_px': sm['mm_per_px'], 'dimensione_px': sm['dimensione_px'],
       'nastro_m': e, 'riferimento': sm['riferimento'] + ' Stalli rettangolari dalle misure a nastro; posizione dalla mappa.',
       'corsia': corsia, 'stalli': stalli}
yaml.safe_dump(out, open(os.path.join(cart, 'scena_nastro.yaml'), 'w'), sort_keys=False, allow_unicode=True)
for s in stalli: print(s['id'], s['angoli_m'][0], s['lunghezza_centri_m'], s['profondita_centri_m'])
