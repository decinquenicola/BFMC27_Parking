"""Verifica offline di occupancy_grid_node.py sulle bag MCAP, senza ROS. Logica della versione del 17/12:
ENABLE ON azzera (se mai ricevuto si procede), MAPPING avvia l'accumulo, il primo stato successivo (MAPPING_DONE o IDLE)
fissa t_end; si accettano ancora per tail_s i dati con stamp <= t_end, poi si calcolano gli stalli definitivi. now() = istante di registrazione del messaggio (come con ros2 bag play --clock).
Uso: python3 verifica_nodo.py <occupancy_grid_node.py> <cartella_out> <bag> [<bag> ...]"""
import sys, os, glob, importlib.util, numpy as np, cv2
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory
spec = importlib.util.spec_from_file_location('ogn', sys.argv[1]); ogn = importlib.util.module_from_spec(spec); spec.loader.exec_module(ogn)
out = sys.argv[2]; os.makedirs(out, exist_ok=True)
SCAN_DT, CAM_LAT = -0.10, 0.62; TAIL = CAM_LAT + 0.2
TOP = ['/odometry/filtered', '/scan', '/mask_frame_topic', '/perspective_ROI_frame_topic', '/parking_sub_state', '/sw_enabled', '/parking_input']
st = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9
for bag in sys.argv[3:]:
    nome = os.path.basename(bag.rstrip('/')); f = glob.glob(os.path.join(bag, '*.mcap'))[0]
    core = ogn.GridCore(); enabled = None; active = False; t_map = None; t_end = None; end_state = ''; stalli = None; info = []; n = dict(scan=0, mask=0); pin = None
    t0 = None
    with open(f, 'rb') as fh:
        for _, ch, msg, m in make_reader(fh, decoder_factories=[DecoderFactory()]).iter_decoded_messages(topics=TOP, log_time_order=True):
            now = msg.log_time / 1e9; t0 = t0 or now; tp = ch.topic
            if active and t_end is not None and now >= t_end + TAIL:      # check_end
                active = False; stalli, _ = core.stalli(t_map, t_end, **({"occ_min": 0.015, "obj_min": 0.010} if "occ_min" in ogn.GridCore.stalli.__code__.co_varnames else {})); info.append('%.1fs fine accumulo dopo %s (scan %d, maschere %d)' % (now - t0, end_state, n['scan'], n['mask'])); t_map = None
            inw = lambda t: active and t >= t_map and (t_end is None or t <= t_end)
            if tp == '/odometry/filtered':
                q = m.pose.pose.orientation; yaw = np.arctan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
                if inw(st(m.header)): core.track.append((m.pose.pose.position.x, m.pose.pose.position.y))
                core.add_odom(st(m.header), m.pose.pose.position.x, m.pose.pose.position.y, yaw)
            elif tp == '/scan':
                if inw(st(m.header) + SCAN_DT) and core.add_scan(st(m.header) + SCAN_DT, m.angle_min, m.angle_increment, m.ranges): n['scan'] += 1
            elif tp == '/perspective_ROI_frame_topic':
                if core.fov is None and m.encoding == 'bgr8': core.set_fov(np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3))
            elif tp == '/mask_frame_topic':
                t = st(m.header) or (now - CAM_LAT)
                if inw(t):
                    mk = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width]
                    if core.add_mask(t, mk): n['mask'] += 1
            elif tp == '/sw_enabled':
                info.append('%.1fs sw_enabled=%s' % (now - t0, m.data))
                if m.data != enabled:
                    enabled, active, t_end = m.data, False, None
                    if enabled: core.track.clear(); core.odo.clear(); core.odo_t.clear(); core.reset_pending = True; t_map = None
            elif tp == '/parking_input': pin = 'line1=%.3f line2=%.3f car_x=%.3f right=%s' % (m.line1_m, m.line2_m, m.car_x_m, m.park_right)
            elif tp == '/parking_sub_state':
                s = m.data.strip()
                if enabled is False:
                    if s in ('MAPPING', 'MAPPING_DONE'): info.append('%.1fs %s IGNORATO (enabled=False)' % (now - t0, s))
                    continue
                if s == 'MAPPING' and not active:
                    core.track.clear(); core.reset(now); t_map = now; t_end = None; active = True; n = dict(scan=0, mask=0); info.append('%.1fs MAPPING' % (now - t0))
                elif s != 'MAPPING' and active and t_end is None:
                    t_end = now; end_state = s; info.append('%.1fs %s (chiude MAPPING)' % (now - t0, s))
    print('\n=== %s' % nome); [print('  ' + x) for x in info]
    print('  macchina /parking_input:', pin)
    if stalli is None: print('  NESSUN CALCOLO DEGLI STALLI'); continue
    for i, s in enumerate(sorted(stalli, key=lambda s: (s['lato'], s['s0']))):
        print('  %s s=[%.2f, %.2f] L=%.2f  copertura %3.0f%%  area occupata %4.0f cm2 -> %s' % (s['lato'], s['s0'], s['s1'], s['s1'] - s['s0'], s['copertura'] * 100, s['area_occ_cm2'], s['stato']))
    cv2.imwrite(os.path.join(out, nome + '_nodo.png'), core.render(stalli))
