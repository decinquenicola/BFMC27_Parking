"""Passo 1 per bag sqlite3 (.db3, seconda auto): stesso formato di cache di 01_extract.py + frame ogni 5 cm con CSV.
Uso: python3 01b_extract_db3.py <cartella_bag> <cache> <cartella_output> [passo_m=0.05]"""
import sys, os, math, csv, pathlib, numpy as np, cv2
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore, get_types_from_msg
TS = get_typestore(Stores.ROS2_HUMBLE); TS.register(get_types_from_msg('float32 vel\nfloat32 radius', 'custom_msgs/msg/MotionControl'))
bag, cache, outdir = sys.argv[1:4]; step = float(sys.argv[4]) if len(sys.argv) > 4 else 0.05
name = os.path.basename(bag.rstrip('/'))
yaw = lambda q: math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
T = ['/perspective_ROI_frame_topic','/odometry/filtered','/odom_encoder','/scan','/motion_control','/imu/data','/sw_enabled','/cam0_frame_topic']
fr=[]; bt=[]; odo=[]; cov=[]; enc=[]; sc=[]; mc=[]; imu=[]; sw=[]; cam=[]; camt=[]
with AnyReader([pathlib.Path(bag)], default_typestore=TS) as r:
    for c, t, raw in r.messages(connections=[c for c in r.connections if c.topic in T]):
        x = r.deserialize(raw, c.msgtype); t = t/1e9
        if c.topic == T[0]: fr.append(np.frombuffer(x.data, np.uint8).reshape(x.height, x.width, 3).copy()); bt.append(t)
        elif c.topic == T[1]:
            p = x.pose.pose.position; odo.append((t, p.x, p.y, yaw(x.pose.pose.orientation), x.twist.twist.linear.x, x.twist.twist.angular.z))
            C = x.pose.covariance; cov.append((t, C[0], C[7], C[35]))
        elif c.topic == T[2]: enc.append((t, x.twist.twist.linear.x, x.twist.twist.angular.z))
        elif c.topic == T[3]:
            rg = np.full(460, np.nan, np.float32); rg[:len(x.ranges)] = x.ranges; sc.append((t, x.angle_min, x.angle_increment, len(x.ranges), rg))
        elif c.topic == T[4]: mc.append((t, x.vel, x.radius))
        elif c.topic == T[5]: imu.append((t, yaw(x.orientation), x.angular_velocity.z))
        elif c.topic == T[6]: sw.append((t, int(x.data)))
        elif c.topic == T[7] and len(cam) < 400 and (not camt or t-camt[-1] > 0.5):
            cam.append(np.frombuffer(x.data, np.uint8).reshape(x.height, x.width, -1).copy()); camt.append(t)
bt = np.array(bt); odo = np.array(odo); np.save(f'{cache}/{name}_bev.npy', np.stack(fr))
np.savez(f'{cache}/{name}.npz', bev_t=bt, odo=odo, cov=np.array(cov), enc=np.array(enc), mc=np.array(mc), imu=np.array(imu), sw=np.array(sw),
         scan_t=np.array([s[0] for s in sc]), scan_a0=np.array([s[1] for s in sc]), scan_da=np.array([s[2] for s in sc]),
         scan_n=np.array([s[3] for s in sc]), scan_r=np.stack([s[4] for s in sc]))
od = os.path.join(outdir, f'frames_{name}'); os.makedirs(od, exist_ok=True)
for im, t in zip(cam[::max(1, len(cam)//6)], camt[::max(1, len(cam)//6)]): cv2.imwrite(f'{od}/cam0_{t-bt[0]:05.1f}s.png', im)
X = np.interp(bt, odo[:,0], odo[:,1]); Y = np.interp(bt, odo[:,0], odo[:,2]); TH = np.interp(bt, odo[:,0], np.unwrap(odo[:,3])); V = np.interp(bt, odo[:,0], odo[:,4])
mca = np.array(mc); k = (np.searchsorted(mca[:,0], bt)-1).clip(0); cmd_v, cmd_r = mca[k,1], mca[k,2]
sct = np.array([s[0] for s in sc]); si = np.abs(sct[None,:]-bt[:,None]).argmin(1)
sel = [0]; acc = 0
for i in range(1, len(bt)):
    acc += math.hypot(X[i]-X[i-1], Y[i]-Y[i-1])
    if acc >= step: sel.append(i); acc = 0
with open(f'{od}/frames.csv', 'w', newline='') as fh:
    w = csv.writer(fh); w.writerow(['file','idx','t_bag_s','t_rel_s','x_m','y_m','yaw_rad','v_odom','cmd_vel','cmd_radius','fase','scan_idx','dt_scan_s'])
    for i in sel:
        fase = 'avanti' if cmd_v[i] > 0.01 else ('retro' if cmd_v[i] < -0.01 else 'ferma'); fn = f'{name}_{i:05d}.png'; cv2.imwrite(f'{od}/{fn}', fr[i])
        w.writerow([fn,i,f'{bt[i]:.4f}',f'{bt[i]-bt[0]:.3f}',f'{X[i]:.4f}',f'{Y[i]:.4f}',f'{TH[i]:.5f}',f'{V[i]:.3f}',f'{cmd_v[i]:.3f}',f'{cmd_r[i]:.2f}',fase,si[i],f'{sct[si[i]]-bt[i]:+.3f}'])
print(f'{name}: BEV {len(bt)}, frame salvati {len(sel)}, cam0 salvati {len(cam[::max(1,len(cam)//6)])}, cam0 {cam[0].shape if cam else None}')
