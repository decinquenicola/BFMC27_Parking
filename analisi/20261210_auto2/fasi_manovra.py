"""Fasi della manovra di parcheggio della macchina (baseline a 3 archi) dalle bag MCAP del 10/12.
Per ogni fase: durata, distanza percorsa con segno (velocita' STM32 integrata), sterzo medio/min/max, yaw.
Uso: python3 fasi_manovra.py <cartella_bag> [...]"""
import sys, os, glob, numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory
TOP = ['/parking_sub_state', '/current_state', '/parking_input', '/serial_com/current_speed', '/serial_com/servo_angle',
       '/serial_com/relative_yaw', '/odometry/filtered', '/lock_decision', '/unlock_decision', '/decision']
for d in sys.argv[1:]:
    f = glob.glob(os.path.join(d, '*.mcap'))[0]; ST = []; V = []; D = []; Y = []; O = []; misc = []
    with open(f, 'rb') as fh:
        for sch, ch, msg, m in make_reader(fh, decoder_factories=[DecoderFactory()]).iter_decoded_messages(topics=TOP):
            t = msg.log_time/1e9; tp = ch.topic
            if tp in ('/parking_sub_state', '/current_state'): ST.append((t, tp.split('/')[-1], m.data))
            elif tp == '/parking_input': ST.append((t, 'input', 'line1=%.3f line2=%.3f car_x=%.3f right=%s' % (m.line1_m, m.line2_m, m.car_x_m, m.park_right)))
            elif tp == '/serial_com/current_speed': V.append((t, m.data))
            elif tp == '/serial_com/servo_angle': D.append((t, m.data))
            elif tp == '/serial_com/relative_yaw': Y.append((t, m.data))
            elif tp == '/odometry/filtered': p = m.pose.pose.position; q = m.pose.pose.orientation; O.append((t, p.x, p.y, 2*np.arctan2(q.z, q.w)))
            elif tp in ('/lock_decision', '/unlock_decision'): ST.append((t, tp[1:], m.data))
            elif tp == '/decision' and (not misc or misc[-1][1] != m.data): misc.append((t, m.data))
    V, D, Y, O = map(np.array, (V, D, Y, O)); t0 = V[0, 0]
    print(f'\n=== {os.path.basename(d)}  (velocita: unita STM32, mediana |v| in moto = {np.median(np.abs(V[np.abs(V[:,1])>1e-3,1])):.3f})')
    print('  decisioni:', ' -> '.join(f'{x[1]}@{x[0]-t0:.1f}' for x in misc)[:400])
    ps = [(t, s) for t, k, s in ST if k == 'parking_sub_state']
    for t, k, s in ST:
        if k != 'parking_sub_state': print(f'  {t-t0:6.2f}s {k}: {s}')
    for i, (t, s) in enumerate(ps):
        t1 = ps[i+1][0] if i+1 < len(ps) else V[-1, 0]
        sel = (V[:, 0] >= t) & (V[:, 0] < t1)
        if sel.sum() < 2: continue
        dist = np.trapezoid(V[sel, 1], V[sel, 0]); ds = (D[:, 0] >= t) & (D[:, 0] < t1)
        yaw = np.interp([t, t1], Y[:, 0], np.degrees(np.unwrap(np.radians(Y[:, 1])))) if len(Y) else [np.nan, np.nan]
        print(f'  {t-t0:6.2f}s {s:22s} {t1-t:5.2f}s  dist {dist:+7.3f}  sterzo media {D[ds,1].mean():+6.1f} [{D[ds,1].min():+5.1f},{D[ds,1].max():+5.1f}]  dyaw {yaw[1]-yaw[0]:+7.2f}')
