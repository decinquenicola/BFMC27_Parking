"""Stalli di parcheggio liberi/occupati dalla griglia (LiDAR + linee BEV).
Uso: python stalli.py bag.mcap out_prefix
Stallo = rettangolo L x D accanto alla corsia, delimitato da due linee trasversali.
Stato calcolato sulla griglia accumulata fino a fine MAPPING (o fine bag)."""
import argparse, numpy as np, cv2
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory
ap=argparse.ArgumentParser(); ap.add_argument('bag'); ap.add_argument('out')
ap.add_argument('--res',type=float,default=0.02); ap.add_argument('--size',type=float,default=8.0)
ap.add_argument('--k',type=float,default=274.0); ap.add_argument('--x0',type=float,default=0.405)
ap.add_argument('--laser_x',type=float,default=0.28); ap.add_argument('--scan_dt',type=float,default=-0.10)
ap.add_argument('--rmax',type=float,default=4.0)
ap.add_argument('--L',type=float,default=0.77, help='lunghezza stallo lungo strada [m]')
ap.add_argument('--D',type=float,default=0.36, help='profondita stallo [m]')
ap.add_argument('--lane_half',type=float,default=0.18, help='semilarghezza corsia [m]')
ap.add_argument('--margin',type=float,default=0.04, help='margine interno escluso (linee dipinte) [m]')
ap.add_argument('--fino_a',default='MAPPING_DONE', help='stato FSM a cui congelare la griglia; "" = tutto il bag')
ap.add_argument('--min_hits',type=int,default=3)
a=ap.parse_args()

S=[];O=[];M=[];C=None;ST=[]
with open(a.bag,'rb') as fh:
    for sch,ch,msg,m in make_reader(fh,decoder_factories=[DecoderFactory()]).iter_decoded_messages(
            topics=['/scan','/odometry/filtered','/mask_frame_topic','/perspective_ROI_frame_topic','/parking_sub_state','/parking_input']):
        t=msg.log_time/1e9
        if ch.topic=='/scan': S.append((t+a.scan_dt,m.angle_min,m.angle_increment,np.array(m.ranges,float)))
        elif ch.topic=='/odometry/filtered':
            p=m.pose.pose.position;q=m.pose.pose.orientation;O.append((t,p.x,p.y,2*np.arctan2(q.z,q.w)))
        elif ch.topic=='/mask_frame_topic': M.append((t,np.frombuffer(m.data,np.uint8).reshape(m.height,m.width)))
        elif ch.topic=='/perspective_ROI_frame_topic':
            if C is None: C=np.frombuffer(m.data,np.uint8).reshape(m.height,m.width,3).max(2)>0
        elif ch.topic=='/parking_sub_state': ST.append((t,m.data))
        else: ST.append((t,'PARKING_INPUT line1=%.3f line2=%.3f car_x=%.3f right=%s'%(m.line1_m,m.line2_m,m.car_x_m,m.park_right)))
O=np.array(O);O[:,3]=np.unwrap(O[:,3])
t_map=[t for t,s in ST if s=='MAPPING']; t_end=[t for t,s in ST if s==a.fino_a] if a.fino_a else []
t0=t_map[0] if t_map else O[0,0]; t1=t_end[0] if t_end else O[-1,0]
print('finestra griglia: %.2f -> %.2f s dal primo msg odom'%(t0-O[0,0],t1-O[0,0])); [print('  stato %.2f %s'%(t-O[0,0],s)) for t,s in ST]
def pose(t): return [np.interp(t,O[:,0],O[:,i]) for i in (1,2,3)]
N=int(a.size/a.res); c0=np.array(pose(t0)[:2])-a.size/2
w2g=lambda xy: np.floor((xy-c0)/a.res).astype(np.int32)
lid=np.zeros((N,N),np.float32); hits=np.zeros((N,N),np.uint16); lin=np.zeros((N,N),np.float32)
for ts,a0,da,rg in S:
    if ts>t1: break
    x,y,th=pose(ts); ang=a0+da*np.arange(len(rg))
    hit=np.isfinite(rg)&(rg>0.12)&(rg<a.rmax); r=np.where(hit,rg,a.rmax)
    lx=a.laser_x+r*np.cos(ang); ly=r*np.sin(ang)
    body=(lx>-0.15)&(lx<0.45)&(np.abs(ly)<0.14); hit&=~body   # scarta i colpi sulla carrozzeria (settore posteriore 150-220 deg)
    P=np.c_[x+lx*np.cos(th)-ly*np.sin(th), y+lx*np.sin(th)+ly*np.cos(th)]
    o=w2g(np.array([[x+a.laser_x*np.cos(th),y+a.laser_x*np.sin(th)]]))[0]; g=w2g(P)
    free=np.zeros((N,N),np.uint8); cv2.fillPoly(free,[np.vstack([o[None],g]).reshape(-1,1,2)],1)
    gh=g[hit]; ok=(gh>=0).all(1)&(gh<N).all(1); gh=gh[ok]
    occ=np.zeros((N,N),np.uint8); occ[gh[:,1],gh[:,0]]=1; occ=cv2.dilate(occ,np.ones((2,2),np.uint8))
    free[occ>0]=0; hits+=occ
    lid+=-0.4*free+0.85*occ; np.clip(lid,-4,4,out=lid)
H,W=M[0][1].shape; vv,uu=np.mgrid[0:H,0:W]; bx=a.x0+(H-1-vv)/a.k; by=(W/2-uu)/a.k
fov=C if C is not None else np.ones((H,W),bool)
for ts,mk in M:
    if ts>t1: break
    x,y,th=pose(ts); X=x+bx*np.cos(th)-by*np.sin(th); Y=y+bx*np.sin(th)+by*np.cos(th)
    g=w2g(np.c_[X[fov],Y[fov]]); val=mk[fov]>127; ok=(g>=0).all(1)&(g<N).all(1); g=g[ok]; val=val[ok]
    upd=np.zeros((N,N),np.float32); cnt=np.zeros((N,N),np.float32)
    np.add.at(upd,(g[:,1],g[:,0]),np.where(val,0.9,-0.3)); np.add.at(cnt,(g[:,1],g[:,0]),1)
    lin+=np.where(cnt>0,upd/np.maximum(cnt,1),0); np.clip(lin,-4,4,out=lin)
obs=((hits>=a.min_hits)|(lid>1.0))
# --- sistema strada: origine = posa a inizio MAPPING, asse s lungo la direzione media di marcia
i0,i1=np.searchsorted(O[:,0],[t0,t1])
seg=O[i0:max(i1,i0+2)]
xr,yr=seg[0,1],seg[0,2]; d=seg[-1,1:3]-seg[0,1:3]
psi=np.arctan2(d[1],d[0]) if np.hypot(*d)>0.3 else np.median(seg[:,3])
def to_road(X,Y): dx,dy=X-xr,Y-yr; return dx*np.cos(psi)+dy*np.sin(psi), -dx*np.sin(psi)+dy*np.cos(psi)
def from_road(s,dd): return xr+s*np.cos(psi)-dd*np.sin(psi), yr+s*np.sin(psi)+dd*np.cos(psi)
gy,gx=np.mgrid[0:N,0:N]; CX=c0[0]+(gx+0.5)*a.res; CY=c0[1]+(gy+0.5)*a.res
Sg,Dg=to_road(CX,CY)
# lato corsia: affina la semilarghezza con il picco delle linee lungo strada
smin,smax=-0.5,np.hypot(*d)+1.5
linmask=(lin>1.0)&(Sg>smin)&(Sg<smax)
edges={}
for side,sg in (('sx',1),('dx',-1)):
    dd=sg*Dg[linmask]; h,e=np.histogram(dd,bins=np.arange(0.08,0.32,0.01))
    edges[side]=(e[np.argmax(h)]+0.005) if h.max()>10 else a.lane_half
# linee trasversali: istogramma lungo s delle celle linea nella fascia dello stallo
stalli=[]
for side,sg in (('sx',1),('dx',-1)):
    e=edges[side]; band=linmask&(sg*Dg>e+0.08)&(sg*Dg<e+a.D-0.05)
    h,ed=np.histogram(Sg[band],bins=np.arange(smin,smax,0.02)); h=np.convolve(h,[1,2,1],'same')
    peaks=[ (ed[i]+0.01,h[i]) for i in range(1,len(h)-1) if h[i]>=max(h[i-1],h[i+1]) and h[i]>=6]
    peaks.sort(key=lambda p:-p[1]); sel=[]
    for p,_ in peaks:
        if all(abs(p-q)>0.3 for q in sel): sel.append(p)
    sel.sort()
    # coppie di linee a distanza ~L, anche non consecutive (un ostacolo nello stallo puo' creare una finta linea trasversale)
    used=-1e9
    for i,p in enumerate(sel):
        if p<used-0.05: continue
        cand=[q for q in sel[i+1:] if abs((q-p)-a.L)<0.2]
        if cand:
            q=min(cand,key=lambda q:abs((q-p)-a.L)); stalli.append(dict(lato=side,s0=p,s1=q,d0=e,d1=e+a.D,sg=sg)); used=q
    print('lato',side,'bordo corsia %.2f m, linee trasversali a s='%e,[round(v,2) for v in sel])
# --- stato di ciascuno stallo
cell=a.res**2
for st in stalli:
    m=a.margin; sg=st['sg']
    inside=(Sg>st['s0']+m)&(Sg<st['s1']-m)&(sg*Dg>st['d0']+m)&(sg*Dg<st['d1']-m)
    n=inside.sum(); seen=(np.abs(lid)>0.5)|obs
    cov=(seen&inside).sum()/n; occ_area=(obs&inside).sum()*cell
    # oggetto piu grande dentro lo stallo
    k,lab,stt,_=cv2.connectedComponentsWithStats((obs&inside).astype(np.uint8),8)
    big=stt[1:,4].max()*cell if k>1 else 0
    if occ_area>=0.004 and big>=0.002: stato='OCCUPATO'
    elif cov>=0.6: stato='LIBERO'
    else: stato='SCONOSCIUTO'
    st.update(copertura=cov,area_occ_cm2=occ_area*1e4,ogg_max_cm2=big*1e4,stato=stato)
    print('stallo %s s=[%.2f,%.2f] copertura %.0f%%  area occupata %.0f cm2  -> %s'%(st['lato'],st['s0'],st['s1'],cov*100,occ_area*1e4,stato))
# --- immagine
img=np.full((N,N,3),205,np.uint8); img[lid<-0.5]=255; img[lin>1.0]=(255,150,40); img[obs]=(0,0,220)
tr=w2g(O[:,1:3]); cv2.polylines(img,[tr.reshape(-1,1,2)],False,(0,170,0),1)
Z=3; big_img=cv2.resize(cv2.flip(img,0),None,fx=Z,fy=Z,interpolation=cv2.INTER_NEAREST)
col={'LIBERO':(0,190,0),'OCCUPATO':(0,0,255),'SCONOSCIUTO':(0,200,255)}
for st in stalli:
    sg=st['sg']; cs=[(st['s0'],sg*st['d0']),(st['s1'],sg*st['d0']),(st['s1'],sg*st['d1']),(st['s0'],sg*st['d1'])]
    P=np.array([from_road(s,dd) for s,dd in cs]); g=(P-c0)/a.res; g[:,1]=N-g[:,1]; g=(g*Z).astype(np.int32)
    cv2.polylines(big_img,[g.reshape(-1,1,2)],True,col[st['stato']],3)
    c=g.mean(0).astype(int); cv2.putText(big_img,st['stato'],(c[0]-40,c[1]),cv2.FONT_HERSHEY_SIMPLEX,0.6,col[st['stato']],2,cv2.LINE_AA)
# ritaglio attorno alla strada
P=np.array([from_road(s,dd) for s in (smin,smax) for dd in (-0.9,0.9)]); g=(P-c0)/a.res; g[:,1]=N-g[:,1]; g*=Z
x0,y0=np.clip(g.min(0).astype(int)-60,0,None); x1,y1=g.max(0).astype(int)+60
cv2.imwrite(a.out+'_stalli.png',big_img[y0:y1,x0:x1])
with open(a.out+'_stalli.csv','w') as f:
    f.write('lato,s0_m,s1_m,copertura,area_occ_cm2,ogg_max_cm2,stato\n')
    for st in stalli: f.write('%s,%.3f,%.3f,%.2f,%.0f,%.0f,%s\n'%(st['lato'],st['s0'],st['s1'],st['copertura'],st['area_occ_cm2'],st['ogg_max_cm2'],st['stato']))
