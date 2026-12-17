# perception/allineamento_bev – Allineamento frame BEV (Membro 2)

Cartella autosufficiente: script, configurazioni, cache dei fotogrammi, calibrazione e risultati. I percorsi sono relativi a questa cartella.

## Contenuto
- `allinea_bev.py <config> test|confronto|catena|laterale [run ...]`: pre-allineamento odometrico + phaseCorrelate, ECC, concatenazione SE(2), mosaici, rette robuste.
  Variabili d'ambiente: `PASSO_M` (passo della catena, default 0.03), `MOSAICI=0` (solo pose).
- `config/`: una configurazione per BEV (bev_originale, bev_v2, bev_calibrata): dimensioni, mappa pixel→auto, ritardo, ROI, soglie, cartella cache.
- `cache/` (~1.1 GB): per ogni run
  - `run_on_XX.npz`: odometria EKF, encoder, IMU, scan, comandi, tempi della BEV a 20 Hz (`bev_t`)
  - `run_on_XX_bev.npy`: frame della BEV originale (20 Hz), come pubblicati dall'auto
  - `run_on_XX_cam.npz`: stessi dati, con `bev_t` = tempi dei frame cam0 (~10 Hz)
  - `run_on_XX_bevv2.npy`, `run_on_XX_bevcal.npy`: BEV v2 e BEV calibrata, ricavate dai frame cam0
- `calibrazione/`: mappe `auto2_mapx.npy`, `auto2_mapy.npy` (cv2.remap, immagine 2304x1296 → BEV 328x153), `auto2_bev_maps.yaml` (stesse mappe per C++), intrinseci, omografia del pavimento, asse auto.
- `estrai_bev_da_cam0.py`: rigenera la cache delle BEV v2 e calibrata dai bag (`python3 estrai_bev_da_cam0.py <bag/20261201> cache calibrazione run_on_01 run_on_02 run_on_03`). Richiede `rosbags`; legge i .db3 con sqlite3.
- `test_deriva_roi.py`, `test_deriva_curve.py`: diagnosi del residuo laterale.
- `risultati/`: per ogni BEV, CSV delle coppie, catene, rette, figure; `risultati/riepilogo_generale.csv`; `_mosaici_*.npz` sono intermedi letti da `laterale`.
- `NOTA.md`: conclusioni e criticità.

## Requisiti
Python 3, numpy, opencv-python, scipy, matplotlib (+ rosbags solo per rigenerare la cache).

## Esempio
```
python3 allinea_bev.py config/bev_calibrata.json test run_on_01
python3 allinea_bev.py config/bev_calibrata.json confronto
python3 allinea_bev.py config/bev_calibrata.json catena run_on_01
python3 allinea_bev.py config/bev_calibrata.json laterale run_on_01
```

## Mappa e maschera binaria
`python3 mappa.py <config> <cartella_catena> run_on_XX` produce, nella cartella della catena (es. `risultati/bev_calibrata_ecc_trasl`):
- `mappa_run_on_XX.png`: mosaico del pavimento, 4 mm/px; `mappa_annotata_run_on_XX.png`: con assi in metri e traiettorie
- `maschera_blu_run_on_XX.png`: maschera binaria del nastro blu (255 = nastro; pixel osservato blu in >30% dei frame, tonalità HSV 85–135, saturazione >40, pulizia morfologica, macchie < 10 cm² eliminate)
- `area_osservata_run_on_XX.png`: 255 = pavimento visto dalla camera
- `mappa_run_on_XX.json`: georeferenziazione (colonna = (x − x_min)/ris, riga = (y_max − y)/ris; origine = asse posteriore alla partenza, x lungo la direzione iniziale)
- `_verifica_maschera_run_on_XX.png`: maschera sovrapposta alla mappa, per controllo
