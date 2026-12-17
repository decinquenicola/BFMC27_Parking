"""Curvatura reale dell'auto 2 in funzione dello sterzo, dalle bag del 10/12: kappa = d(yaw)/ds
(yaw relativo IMU, distanza integrata dalla velocita' STM32), su finestre di 0,10 m a sterzo quasi costante.
Uso: python3 curvatura_reale.py <bag> [...]"""
import sys, glob, os, numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory
R = []
for d in sys.argv[1:]:
    f = glob.glob(os.path.join(d, '*.mcap'))[0]; V = []; D = []; Y = []
    with open(f, 'rb') as fh:
        for _, ch, msg, m in make_reader(fh, decoder_factories=[DecoderFactory()]).iter_decoded_messages(
                topics=['/serial_com/current_speed', '/serial_com/servo_angle', '/serial_com/relative_yaw']):
            (V if ch.topic.endswith('speed') else D if ch.topic.endswith('angle') else Y).append((msg.log_time/1e9, m.data))
    V, D, Y = map(np.array, (V, D, Y)); t = V[:, 0]
    s = np.concatenate([[0], np.cumsum(np.abs(V[1:, 1])*np.diff(t))])          # distanza assoluta
    yaw = np.unwrap(np.radians(np.interp(t, Y[:, 0], Y[:, 1]))); dl = np.interp(t, D[:, 0], D[:, 1])
    i = 0
    while i < len(t):
        j = np.searchsorted(s, s[i] + 0.10)
        if j >= len(t): break
        if abs(V[i:j, 1]).min() > 0.05 and np.ptp(dl[i:j]) < 1.5 and np.all(np.sign(V[i:j, 1]) == np.sign(V[i, 1])):
            k = (yaw[j]-yaw[i])/(s[j]-s[i])*np.sign(V[i, 1])
            R.append((dl[i:j].mean(), np.sign(V[i, 1]), k, os.path.basename(d)))
        i = j
R = np.array([r[:3] for r in R], float)
print('finestre', len(R))
for lo, hi in [(-21, -18.5), (-18.5, -12), (-12, -6), (-6, -2), (-2, 2), (2, 6), (6, 12), (12, 18.5), (18.5, 21)]:
    for dr in (1, -1):
        sel = (R[:, 0] >= lo) & (R[:, 0] < hi) & (R[:, 1] == dr)
        if sel.sum() >= 2:
            k = np.median(R[sel, 2]); dm = R[sel, 0].mean()
            print(f'sterzo {dm:+6.1f} deg  {"avanti" if dr>0 else "retro "}  n={sel.sum():3d}  kappa {k:+.3f} 1/m  R={1/abs(k) if abs(k)>1e-3 else float("inf"):.2f} m  passo equivalente {abs(np.tan(np.radians(dm))/k) if abs(k)>0.05 else float("nan"):.3f} m')
