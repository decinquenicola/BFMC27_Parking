"""Prototipo occupancy grid con memoria: layer LiDAR (log-odds, ray casting) + layer linee (maschera BEV di bordo).
Uso: python3 griglia_offline.py bag.mcap out_prefix [--x0 0.405] [--k 274]"""
import sys, argparse, numpy as np, cv2
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory
ap=argparse.ArgumentParser(); ap.add_argument('bag'); ap.add_argument('out')
ap.add_argument('--res',type=float,default=0.02); ap.add_argument('--size',type=float,default=8.0)
ap.add_argument('--k',type=float,default=274.0, help='px/m BEV di bordo')
ap.add_argument('--x0',type=float,default=0.405, help='distanza bordo inferiore BEV da base_footprint [m]')
ap.add_argument('--laser_x',type=float,default=0.28); ap.add_argument('--scan_dt',type=float,default=-0.10)
ap.add_argument('--cam_dt',type=float,default=0.0); ap.add_argument('--rmax',type=float,default=4.0)
a=ap.parse_args()
L_OCC,L_FREE,L_MIN,L_MAX=0.85,-0.4,-4.0,4.0; C_HIT,C_MISS=0.9,-0.3
S=[];O=[];M=[]
with open(a.bag,'rb') as fh:
    for sch,ch,msg,m in make_reader(fh,decoder_factories=[DecoderFactory()]).iter_decoded_messages(topics=['/scan','/odometry/filtered','/mask_frame_topic','/perspective_ROI_frame_topic']):
        t=msg.log_time/1e9
        if ch.topic=='/scan': S.append((t+a.scan_dt,m.angle_min,m.angle_increment,np.array(m.ranges,float)))
        elif ch.topic=='/odometry/filtered':
            p=m.pose.pose.position;q=m.pose.pose.orientation;O.append((t,p.x,p.y,2*np.arctan2(q.z,q.w)))
        elif ch.topic=='/mask_frame_topic': M.append((t+a.cam_dt,'m',np.frombuffer(m.data,np.uint8).reshape(m.height,m.width)))
        else: M.append((t+a.cam_dt,'c',cv2.cvtColor(np.frombuffer(m.data,np.uint8).reshape(m.height,m.width,3),cv2.COLOR_BGR2GRAY)))
O=np.array(O);O[:,3]=np.unwrap(O[:,3])
def pose(t): return [np.interp(t,O[:,0],O[:,i]) for i in (1,2,3)]
N=int(a.size/a.res); c0=np.array([O[0,1],O[0,2]])-a.size/2   # griglia fissa in odom centrata sulla partenza
lid=np.zeros((N,N),np.float32); lin=np.zeros((N,N),np.float32)
def w2g(xy): return np.floor((xy-c0)/a.res).astype(np.int32)
for ts,a0,da,rg in S:
    x,y,th=pose(ts); ang=a0+da*np.arange(len(rg))
    hit=np.isfinite(rg)&(rg>0.12)&(rg<a.rmax); r=np.where(hit,rg,a.rmax)
    lx=a.laser_x+r*np.cos(ang); ly=r*np.sin(ang)
    P=np.c_[x+lx*np.cos(th)-ly*np.sin(th), y+lx*np.sin(th)+ly*np.cos(th)]
    o=w2g(np.array([[x+a.laser_x*np.cos(th),y+a.laser_x*np.sin(th)]]))[0]; g=w2g(P)
    free=np.zeros((N,N),np.uint8)
    poly=np.vstack([o[None],g]).reshape(-1,1,2); cv2.fillPoly(free,[poly],1)    # area libera = poligono dei raggi
    gh=g[hit]; ok=(gh>=0).all(1)&(gh<N).all(1); gh=gh[ok]
    occ=np.zeros((N,N),np.uint8); occ[gh[:,1],gh[:,0]]=1; occ=cv2.dilate(occ,np.ones((2,2),np.uint8))
    free[occ>0]=0
    lid+=L_FREE*free+L_OCC*occ; np.clip(lid,L_MIN,L_MAX,out=lid)
# layer linee: proietta maschera BEV nel frame odom
masks=[m for m in M if m[1]=='m']
H,W=masks[0][2].shape
vv,uu=np.mgrid[0:H,0:W]
bx=a.x0+(H-1-vv)/a.k; by=(W/2-uu)/a.k
fov=None
for m in M:
    if m[1]=='c': fov=(m[2]>0); break
for ts,_,mk in masks:
    x,y,th=pose(ts)
    X=x+bx*np.cos(th)-by*np.sin(th); Y=y+bx*np.sin(th)+by*np.cos(th)
    g=w2g(np.c_[X[fov],Y[fov]]); val=mk[fov]>127
    ok=(g>=0).all(1)&(g<N).all(1); g=g[ok]; val=val[ok]
    upd=np.zeros((N,N),np.float32); cnt=np.zeros((N,N),np.float32)
    np.add.at(upd,(g[:,1],g[:,0]),np.where(val,C_HIT,C_MISS)); np.add.at(cnt,(g[:,1],g[:,0]),1)
    lin+=np.where(cnt>0,upd/np.maximum(cnt,1),0); np.clip(lin,L_MIN,L_MAX,out=lin)
sharp=(lin>1).sum()
p=1/(1+np.exp(-lid)); img=np.full((N,N,3),205,np.uint8)
img[lid<-0.5]=255; img[lid>1.0]=0
img[lin>1.0]=(255,120,0)
tr=w2g(O[:,1:3]); cv2.polylines(img,[tr.reshape(-1,1,2)],False,(0,0,255),1)
img=cv2.flip(img,0)
cv2.imwrite(a.out+'_griglia.png',img); np.savez_compressed(a.out+'_griglia.npz',lidar=lid,linee=lin,res=a.res,origin=c0)
print('celle linea',sharp,'celle occ',(lid>1).sum(),'celle libere',(lid<-0.5).sum())
