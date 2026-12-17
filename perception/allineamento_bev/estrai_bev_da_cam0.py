"""Uso: python3 estrai_bev_da_cam0.py <cartella_bag_20261201> cache calibrazione run_on_01 [run_on_02 ...]
Rigenera le BEV dai frame originali /cam0_frame_topic dei bag (sqlite3):
 - bevv2: omografia del Membro 1 (genera_bev_v2.py), 344x172, 3.7344 mm/px, senza correzione lente
 - bevcal: calibrazione 02/12 (lente + pavimento), mappa esatta cv2.remap, 328x153, 4.2614 mm/px
Salva in cache: <run>_bevv2.npy, <run>_bevcal.npy, <run>_cam.npz (tempi cam0 + odometria/encoder del run)."""
import sys, os, pathlib, numpy as np, cv2
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore
bagdir, cache, calib = sys.argv[1], os.path.expanduser(sys.argv[2]), sys.argv[3]; runs = sys.argv[4:]
H_new = np.array([[0.3479444250, -1.1899293979, -243.5788026183], [-0.0268414901, 0.3832424657, -496.1125121638], [-0.0000637532, -0.0066503822, 1.0]])
Hv2 = np.array([[-1, 0, 343], [0, -1, 171], [0, 0, 1.0]]) @ H_new
mx, my = np.load(f'{calib}/auto2_mapx.npy'), np.load(f'{calib}/auto2_mapy.npy')
for run in runs:
    t, v2, cal = [], [], []
    import sqlite3; TS = get_typestore(Stores.ROS2_HUMBLE)
    con = sqlite3.connect(f'file:{bagdir}/{run}/{run}_0.db3?mode=ro', uri=True)
    tid = con.execute("select id from topics where name='/cam0_frame_topic'").fetchone()[0]
    if True:
        for ts, raw in con.execute('select timestamp, data from messages where topic_id=?', (tid,)):
            x = TS.deserialize_cdr(raw, 'sensor_msgs/msg/Image'); img = np.frombuffer(x.data, np.uint8).reshape(x.height, x.width, -1)
            v2.append(cv2.warpPerspective(img, Hv2, (344, 172))); cal.append(cv2.remap(img, mx, my, cv2.INTER_LINEAR, borderValue=0)); t.append(ts/1e9)
    o_ = np.argsort(t); t = list(np.array(t)[o_]); v2 = [v2[k] for k in o_]; cal = [cal[k] for k in o_]
    np.save(f'{cache}/{run}_bevv2.npy', np.stack(v2)); np.save(f'{cache}/{run}_bevcal.npy', np.stack(cal))
    D = dict(np.load(f'{cache}/{run}.npz')); D['bev_t'] = np.array(t); np.savez(f'{cache}/{run}_cam.npz', **D)
    print(run, 'frame cam0', len(t), 'dt mediano %.3f s' % np.median(np.diff(t)), flush=True)
