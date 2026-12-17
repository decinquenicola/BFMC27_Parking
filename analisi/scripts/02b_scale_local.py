"""Passo 2b: scala locale della BEV. Fughe verticali (passo 21 cm, trasversale) e orizzontali (passo 11 cm, longitudinale)."""
import sys, os, json, numpy as np, cv2
from scipy.signal import find_peaks
def sub(prof,pk):
    out=[]
    for p in pk:
        if 0<p<len(prof)-1:
            a,b,c=prof[p-1],prof[p],prof[p+1]; d=a-2*b+c
            out.append(p+(0.5*(a-c)/d if d<0 else 0))
    return out
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); from common import *
cache = sys.argv[1]; res = json.load(open('/tmp/scale.json'))
sel = [(r['run'], r['i']) for r in res if abs(r['ang']) < 1.5]
PU, PV = 0.21, 0.11
vu = []; hv = []   # (u_centro, spacing) e (u_band, v_centro, spacing)
for run, i in sel:
    img = np.array(np.load(f'{cache}/{run}_bev.npy', mmap_mode='r')[i]); th, v = grout(img)
    for r0, r1 in [(5, 45), (45, 85), (85, 125)]:
        c = th[r0:r1].sum(0); n = v[r0:r1].sum(0); ok = n > 0.8*(r1-r0)
        prof = np.where(ok, c/np.maximum(n,1), 0); prof = cv2.GaussianBlur(prof.reshape(1,-1).astype(np.float32),(5,1),1).ravel()
        pk, _ = find_peaks(prof, distance=18, prominence=np.percentile(prof[ok],70) if ok.sum()>50 else 1e9)
        pk = sub(prof,[p for p in pk if ok[max(p-3,0):p+4].all()])
        for a, b in zip(pk, pk[1:]):
            if 20 < b-a < 70: vu.append(((a+b)/2, (r0+r1)/2, b-a))
    for c0 in range(40, 300, 30):
        c = th[:, c0:c0+30].sum(1); n = v[:, c0:c0+30].sum(1); ok = n > 24
        if ok.sum() < 50: continue
        prof = np.where(ok, c/np.maximum(n,1), 0); prof = cv2.GaussianBlur(prof.reshape(-1,1).astype(np.float32),(1,5),1).ravel()
        pk, _ = find_peaks(prof, distance=12, prominence=np.percentile(prof[ok],70))
        pk = sub(prof,[p for p in pk if ok[max(p-3,0):p+4].all()])
        for a, b in zip(pk, pk[1:]):
            if 12 < b-a < 40: hv.append((c0+15, (a+b)/2, b-a))
vu = np.array(vu); hv = np.array(hv)
np.savez('/tmp/scale_local.npz', vu=vu, hv=hv)
print('frame usati', len(sel))
print('\nFughe verticali (passo reale 21 cm) -> px/m trasversale, per posizione u:')
for u0 in range(0, 328, 40):
    m = (vu[:,0] >= u0) & (vu[:,0] < u0+40)
    if m.sum() > 5: s = np.median(vu[m,2]); q=np.percentile(vu[m,2],[25,75]); print(f'  u {u0:3d}-{u0+40:3d}: n={m.sum():4d} passo {s:5.1f} px [IQR {q[0]:.1f}-{q[1]:.1f}] -> {s/PU:6.1f} px/m  (cam0 dichiara {1/MPP:.1f})')
print('\nFughe orizzontali (passo reale 11 cm) -> px/m longitudinale, per u e per v:')
for u0 in range(40, 300, 60):
    for v0 in range(0, 153, 50):
        m = (hv[:,0] >= u0) & (hv[:,0] < u0+60) & (hv[:,1] >= v0) & (hv[:,1] < v0+50)
        if m.sum() > 5: s = np.median(hv[m,2]); print(f'  u {u0:3d}-{u0+60:3d} v {v0:3d}-{v0+50:3d}: n={m.sum():4d} passo {s:5.1f} px -> {s/PV:6.1f} px/m')

# modello lineare della scala: px/m = a + b*u + c*v
A=np.c_[np.ones(len(vu)),vu[:,0],vu[:,1]]; cu=np.linalg.lstsq(A,vu[:,2]/PU,rcond=None)[0]
B=np.c_[np.ones(len(hv)),hv[:,0],hv[:,1]]; cv_=np.linalg.lstsq(B,hv[:,2]/PV,rcond=None)[0]
print('\nmodello trasversale px/m = %.1f %+.3f*u %+.3f*v'%tuple(cu)); print('modello longitud.  px/m = %.1f %+.3f*u %+.3f*v'%tuple(cv_))
for u,v in [(100,76),(164,76),(230,76),(164,20),(164,130)]:
    print(f'  pixel (u={u},v={v}): trasv {cu@[1,u,v]:.1f}  long {cv_@[1,u,v]:.1f} px/m')
np.savez('/tmp/scale_model.npz',cu=cu,cv=cv_)
