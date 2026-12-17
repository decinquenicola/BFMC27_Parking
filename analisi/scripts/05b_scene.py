"""Passo 5b: scena fusa (occupancy + mosaico + linee + traiettoria) e posa finale di parcheggio rispetto allo stallo."""
import sys, os, json, math, numpy as np, cv2
cache, run, out = sys.argv[1], sys.argv[2], sys.argv[3]
P = json.load(open(f'{cache}/mosaic_{run}.json')); G = json.load(open(f'{cache}/occ_{run}.json')); K, ROT, R5 = P['K'], P['ROT'], P['res']
L = np.load(f'{cache}/occ_{run}.npy'); RG = G['res']; gx0, gy1 = G['gx0'], G['gy1']; GH, GW = L.shape
D = np.load(f'{cache}/{run}.npz'); o = D['odo']; mc = D['mc']
c, s = math.cos(-ROT), math.sin(-ROT)
X = K*(o[:,1]-o[0,1]); Y = K*(o[:,2]-o[0,2]); X, Y = c*X-s*Y, s*X+c*Y; TH = np.unwrap(o[:,3])-ROT
# posa di parcheggio: primo stop (encoder fermo per > 1.5 s) dopo l'inizio della prima retromarcia
e = D['enc']; ve = np.interp(o[:,0], e[:,0], e[:,1]); r0 = np.argmax(ve < -0.05); k_end = None; i = r0
while i < len(ve):
    if abs(ve[i]) < 0.005:
        j = i
        while j < len(ve) and abs(ve[j]) < 0.005: j += 1
        if o[min(j, len(ve)-1), 0]-o[i, 0] > 1.5: k_end = (i+j)//2; break
        i = j
    i += 1
xp, yp, tp_ = X[k_end], Y[k_end], TH[k_end]
lines = json.load(open(f'{out}/linee_{run}.json'))
road = max(lines['lungo'], key=lambda r: r['peso'] if r['x_a']-r['x_da'] > 2 else 0)
outer = [r for r in lines['lungo'] if r['y'] < road['y']-0.2]
trs = sorted([r for r in lines['trasv'] if r['y_a'] < road['y']+0.1 or r['y_da'] < road['y']-0.1], key=lambda r: r['x'])
# stallo che contiene la posa finale
stall = None
for a, b in zip(trs, trs[1:]):
    if a['x'] <= xp + 0.15 <= b['x']: stall = (a['x'], b['x'])
yo = outer[0]['y'] if outer else None
print(f'{run}: posa finale (indice odom {k_end}, t={o[k_end,0]-o[0,0]:.1f} s): asse post. x={xp:.3f} y={yp:+.3f} m, yaw={math.degrees(tp_):+.1f} deg')
print(f'  linea lato strada y={road["y"]:+.3f}, linea esterna y={yo:+.3f}' if yo is not None else '  linea esterna non trovata')
if stall and yo is not None:
    xc = 0.5*(stall[0]+stall[1]); yc = 0.5*(road['y']+yo)
    # centro geometrico del veicolo: 0.15 m davanti all'asse posteriore (da -0.03 a +0.33)
    xg, yg = xp+math.cos(tp_)*0.15, yp+math.sin(tp_)*0.15
    corners = np.array([[xp+math.cos(tp_)*dx-math.sin(tp_)*dy, yp+math.sin(tp_)*dx+math.cos(tp_)*dy] for dx, dy in [(-0.03,0.1),(0.33,0.1),(0.33,-0.1),(-0.03,-0.1)]])
    print(f'  stallo: x {stall[0]:.3f}..{stall[1]:.3f} (lungo {stall[1]-stall[0]:.3f} m c-c), y {yo:+.3f}..{road["y"]:+.3f} (largo {road["y"]-yo:.3f} m c-c)')
    print(f'  errore centro veicolo - centro stallo: longitudinale {xg-xc:+.3f} m, laterale {yg-yc:+.3f} m, yaw {math.degrees(tp_):+.1f} deg')
    print(f'  margini (dal centro linea): dietro {corners[:,0].min()-stall[0]:+.3f}, davanti {stall[1]-corners[:,0].max():+.3f}, lato strada {road["y"]-corners[:,1].max():+.3f}, lato esterno {corners[:,1].min()-yo:+.3f} m')
# immagine della scena a 1 cm
RS = 0.01; x0, x1 = P['xmin']-0.5, P['xmin']+0.005*cv2.imread(f'{out}/mosaico_{run}.png').shape[1]+0.5; y1 = P['ymax']+1.0; y0 = y1-3.6
SW, SH = int((x1-x0)/RS), int((y1-y0)/RS)
toG = np.float32([[RS/RG, 0, (x0-gx0)/RG], [0, RS/RG, (gy1-y1)/RG]])
Ls = cv2.warpAffine(L, toG, (SW, SH), flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP, borderValue=0)
img = np.full((SH, SW, 3), 150, np.uint8); img[Ls < -0.5] = 235; img[Ls > 1.0] = (0, 0, 200)
mos = cv2.imread(f'{out}/mosaico_{run}.png'); toM = np.float32([[RS/R5, 0, (x0-P['xmin'])/R5], [0, RS/R5, (P['ymax']-y1)/R5]])
ms = cv2.warpAffine(mos, toM, (SW, SH), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP); m = ms.sum(2) > 0; img[m] = (0.85*ms[m]+0.15*img[m]).astype(np.uint8)
T = lambda x, y: (int((x-x0)/RS), int((y1-y)/RS))
for i in range(0, len(X), 4): cv2.circle(img, T(X[i], Y[i]), 1, (0, 200, 0), -1)
if stall and yo is not None:
    cv2.rectangle(img, T(stall[0], road['y']), T(stall[1], yo), (0, 255, 255), 2)
    cv2.polylines(img, [np.int32([T(*p) for p in corners])], True, (255, 0, 255), 2)
cv2.putText(img, f'{run}: grigio=ignoto, chiaro=libero (LiDAR), rosso=occupato, giallo=stallo, viola=auto a fine manovra', (10, 25), 0, 0.5, (0,0,0), 1)
cv2.imwrite(f'{out}/scena_{run}.png', img)
# dettaglio sullo stallo, sul mosaico a 5 mm
if stall and yo is not None:
    mz = cv2.imread(f'{out}/mosaico_{run}.png'); Tm = lambda x, y: (int(round((x-P['xmin'])/R5)), int(round((P['ymax']-y)/R5)))
    cv2.rectangle(mz, Tm(stall[0], road['y']), Tm(stall[1], yo), (0, 255, 255), 1)
    cv2.polylines(mz, [np.int32([Tm(*p) for p in corners])], True, (255, 0, 255), 2)
    for i in range(0, len(X), 2): cv2.circle(mz, Tm(X[i], Y[i]), 1, (0, 220, 0), -1)
    a, b = Tm(stall[0]-0.4, road['y']+0.45), Tm(stall[1]+0.4, yo-0.25)
    crop = mz[max(a[1],0):b[1], max(a[0],0):b[0]]; cv2.imwrite(f'{out}/stallo_{run}.png', cv2.resize(crop, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST))
