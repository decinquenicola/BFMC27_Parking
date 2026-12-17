"""Passo 1: estrae da un bag MCAP BEV, odometria, encoder, scan, motion_control.
Tempo di riferimento = log_time del bag (gli stamp delle immagini sono 0).
Uso: python3 01_extract.py <cartella_bag> <cartella_cache> <cartella_output> [passo_m=0.05]"""
import sys, glob, math, os, csv, numpy as np, cv2
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory
bag, cache, outdir = sys.argv[1:4]; step = float(sys.argv[4]) if len(sys.argv) > 4 else 0.05
name = os.path.basename(bag.rstrip('/'))
yaw = lambda q: math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
T = ['/perspective_ROI_frame_topic','/odometry/filtered','/odom_encoder','/scan','/motion_control','/imu/data']
f = glob.glob(f'{bag}/*.mcap')[0]
# conta frame per preallocare
meta = make_reader(open(f,'rb')).get_summary().statistics.channel_message_counts
chs = make_reader(open(f,'rb')).get_summary().channels
nb = sum(c for i,c in meta.items() if chs[i].topic==T[0])
frames = np.lib.format.open_memmap(f'{cache}/{name}_bev.npy', 'w+', np.uint8, (nb,153,328,3))
bt=[]; odo=[]; enc=[]; sc=[]; mc=[]; imu=[]; k=0
r = make_reader(open(f,'rb'), decoder_factories=[DecoderFactory()])
for s,ch,msg,x in r.iter_decoded_messages(topics=T):
    t = msg.log_time/1e9
    if ch.topic==T[0]:
        frames[k] = np.frombuffer(bytes(x.data),np.uint8).reshape(x.height,x.width,3); bt.append(t); k+=1
    elif ch.topic==T[1]:
        p=x.pose.pose.position; odo.append((t,p.x,p.y,yaw(x.pose.pose.orientation),x.twist.twist.linear.x,x.twist.twist.angular.z))
    elif ch.topic==T[2]: enc.append((t,x.twist.twist.linear.x,x.twist.twist.angular.z))
    elif ch.topic==T[3]:
        rg=np.full(460,np.nan,np.float32); rg[:len(x.ranges)]=x.ranges
        sc.append((t,x.angle_min,x.angle_increment,len(x.ranges),rg))
    elif ch.topic==T[4]: mc.append((t,x.vel,x.radius))
    elif ch.topic==T[5]: imu.append((t,yaw(x.orientation),x.angular_velocity.z))
frames.flush()
odo=np.array(odo); bt=np.array(bt)
np.savez(f'{cache}/{name}.npz', bev_t=bt, odo=odo, enc=np.array(enc), mc=np.array(mc), imu=np.array(imu),
         scan_t=np.array([s[0] for s in sc]), scan_a0=np.array([s[1] for s in sc]), scan_da=np.array([s[2] for s in sc]),
         scan_n=np.array([s[3] for s in sc]), scan_r=np.stack([s[4] for s in sc]))
# posa interpolata a ogni frame
interp = lambda c: np.interp(bt, odo[:,0], np.unwrap(odo[:,c]) if c==3 else odo[:,c])
X,Y,TH,V = interp(1),interp(2),interp(3),interp(4)
mca=np.array(mc); cmd_v=mca[np.searchsorted(mca[:,0],bt).clip(1,len(mca))-1,1]
cmd_r=mca[np.searchsorted(mca[:,0],bt).clip(1,len(mca))-1,2]
sct=np.array([s[0] for s in sc]); si=np.abs(sct[None,:]-bt[:,None]).argmin(1)
# selezione a passo di percorso
od=os.path.join(outdir,f'frames_{name}'); os.makedirs(od,exist_ok=True)
sel=[0]; acc=0
for i in range(1,nb):
    acc+=math.hypot(X[i]-X[i-1],Y[i]-Y[i-1])
    if acc>=step: sel.append(i); acc=0
with open(f'{od}/frames.csv','w',newline='') as fh:
    w=csv.writer(fh); w.writerow(['file','idx','t_bag_s','t_rel_s','x_m','y_m','yaw_rad','v_odom','cmd_vel','cmd_radius','fase','scan_idx','dt_scan_s'])
    for i in sel:
        fase='avanti' if cmd_v[i]>0.01 else ('retro' if cmd_v[i]<-0.01 else 'ferma')
        fn=f'{name}_{i:05d}.png'; cv2.imwrite(f'{od}/{fn}', frames[i])
        w.writerow([fn,i,f'{bt[i]:.4f}',f'{bt[i]-bt[0]:.3f}',f'{X[i]:.4f}',f'{Y[i]:.4f}',f'{TH[i]:.5f}',f'{V[i]:.3f}',f'{cmd_v[i]:.3f}',f'{cmd_r[i]:.2f}',fase,si[i],f'{sct[si[i]]-bt[i]:+.3f}'])
print(name,'frame tot',nb,'selezionati',len(sel),'| odo',len(odo),'scan',len(sc),'| dt scan max %.3f s'%np.abs(sct[si]-bt).max())
