"""Verifica offline della nuova uscita 'fine zona parcheggi' di parking_fsm (17/12): conteggio dei trattini nella
maschera BEV (stessa funzione _count_dashes), media mobile 1 s, e dove scatterebbe l'abort (armato >= 8, continue <= 3
per 0,30 m). Uso: python3 verifica_fine_zona.py <bag> [...]"""
import sys, glob, os, numpy as np, cv2
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory
ON, OFF, WIN, DIST = 8.0, 3.0, 1.0, 0.30
def count(mask):
    b = (mask > 127).astype(np.uint8); b = cv2.morphologyEx(b, cv2.MORPH_OPEN, np.ones((5, 1), np.uint8))
    _, _, st, _ = cv2.connectedComponentsWithStats(b, 8); h, a = st[1:, 3], st[1:, 4]
    return int(((h >= 5) & (h < 40) & (a >= 12)).sum())
for bag in sys.argv[1:]:
    f = glob.glob(os.path.join(bag, '*.mcap'))[0]; M = []; V = []; S = []
    with open(f, 'rb') as fh:
        for _, ch, msg, m in make_reader(fh, decoder_factories=[DecoderFactory()]).iter_decoded_messages(
                topics=['/mask_frame_topic', '/serial_com/current_speed', '/parking_sub_state']):
            t = msg.log_time / 1e9
            if ch.topic == '/mask_frame_topic': M.append((t, count(np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width])))
            elif ch.topic == '/parking_sub_state': S.append((t, m.data))
            else: V.append((t, m.data))
    V = np.array(V); M = np.array(M, float); t0 = V[0, 0]
    s = np.concatenate([[0], np.cumsum(np.maximum(V[1:, 1], 0) * np.diff(V[:, 0]))]); sM = np.interp(M[:, 0], V[:, 0], s)
    mean = np.array([M[(M[:, 0] > t - WIN) & (M[:, 0] <= t), 1].mean() for t in M[:, 0]])
    tm = [t for t, x in S if x == 'MAPPING']; te = [t for t, x in S if x != 'MAPPING' and tm and t > tm[0]]
    print(f'\n=== {os.path.basename(bag.rstrip("/"))}  maschera {M.shape[0]} frame, trattini/frame mediana {np.median(M[:,1]):.0f} max {M[:,1].max():.0f}')
    if tm: print(f'  MAPPING a {tm[0]-t0:.1f}s (s={np.interp(tm[0],V[:,0],s):.2f} m), finisce a {te[0]-t0 if te else float("nan"):.1f}s')
    # profilo ogni 0,25 m
    for q in np.arange(0, s[-1], 0.25):
        i = np.argmin(abs(sM - q)); print(f'  s={q:4.2f} m  t={M[i,0]-t0:5.1f}s  media trattini {mean[i]:5.1f}', end='')
        st = [x for t, x in S if t <= M[i, 0]]; print(f'   [{st[-1] if st else "-"}]')
    # simulazione della regola durante MAPPING
    if tm:
        armed = False; solid = None; fired = None
        for (t, _), mu, ss in zip(M, mean, sM):
            if t < tm[0] or (te and t > te[0]): continue
            if mu >= ON: armed, solid = True, None
            elif armed and mu <= OFF: solid = ss if solid is None else solid
            else: solid = None
            if solid is not None and ss - solid >= DIST: fired = (t, ss); break
        print('  regola: armata' if armed else '  regola: MAI armata', '| abort a t=%.1fs s=%.2f m' % (fired[0]-t0, fired[1]) if fired else '| nessun abort durante MAPPING')
