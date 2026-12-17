"""Passo 4b: maschera del nastro blu sul mosaico, Hough probabilistica, controllo del passo delle piastrelle sul mosaico."""
import sys, os, json, numpy as np, cv2
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); from common import *
out, run = sys.argv[1], sys.argv[2]; RES = 0.005
mos = cv2.imread(f'{out}/mosaico_{run}.png'); valid = mos.sum(2) > 0
bm = blue_mask(mos) & valid
bm = cv2.morphologyEx(bm.astype(np.uint8)*255, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
cv2.imwrite(f'{out}/blu_{run}.png', bm)
segs = cv2.HoughLinesP(bm, 1, np.pi/360, threshold=30, minLineLength=25, maxLineGap=12)
segs = [] if segs is None else segs.reshape(-1, 4)
vis = mos.copy(); res = []
for x1, y1, x2, y2 in segs:
    ang = (np.degrees(np.arctan2(-(y2-y1), x2-x1)) + 180) % 180
    kind = 'lungo strada' if min(ang, 180-ang) < 15 else ('trasversale' if abs(ang-90) < 15 else 'obliquo')
    col = (0,255,255) if kind == 'lungo strada' else ((0,0,255) if kind == 'trasversale' else (255,0,255))
    cv2.line(vis, (x1,y1), (x2,y2), col, 2); res.append(dict(seg=[int(x1),int(y1),int(x2),int(y2)], ang=float(ang), len_m=float(np.hypot(x2-x1,y2-y1)*RES), tipo=kind))
cv2.imwrite(f'{out}/hough_{run}.png', vis)
json.dump(res, open(f'{out}/hough_{run}.json','w'), indent=1)
# passo delle fughe sul mosaico (deve valere 0.11 m lungo x e 0.21 m lungo y se scala e odometria sono giuste)
g = cv2.cvtColor(mos, cv2.COLOR_BGR2GRAY).astype(np.float32)
th = cv2.morphologyEx(g, cv2.MORPH_TOPHAT, cv2.getStructuringElement(cv2.MORPH_RECT, (9, 9))); th[~valid] = 0; th[bm > 0] = 0
def per(p, lo, hi):
    p = p - p.mean(); n = 8192; F_ = np.abs(np.fft.rfft(p*np.hanning(len(p)), n)); f = np.fft.rfftfreq(n); ok = (f > 1/hi) & (f < 1/lo)
    i = np.argmax(F_*ok); a, b, c = F_[i-1], F_[i], F_[i+1]; return n/(i + 0.5*(a-c)/(a-2*b+c))
rows = valid.sum(1) > 0.5*valid.shape[1]*0.5; cols = valid.sum(0) > 40
px = per((th.sum(0)/np.maximum(valid.sum(0),1))[cols], 12, 35); py = per((th.sum(1)/np.maximum(valid.sum(1),1))[valid.sum(1) > 100], 25, 60)
print(f'{run}: segmenti Hough {len(res)} (lungo strada {sum(r["tipo"]=="lungo strada" for r in res)}, trasversali {sum(r["tipo"]=="trasversale" for r in res)}, obliqui {sum(r["tipo"]=="obliquo" for r in res)})')
print(f'  passo fughe sul mosaico: lungo x {px*RES*100:.2f} cm, lungo y {py*RES*100:.2f} cm  (atteso 11 e 21 se il passo piastrella e\' 10+1 e 20+1)')
